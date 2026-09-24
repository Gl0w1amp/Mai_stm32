/*
 * touch_trace.c
 *
 * Play-time touch trace on MI_05 (report ID 0x31, mode 0x02): the lease, the
 * recording rules and the ring that UsbTx_Task drains into idle slots of the
 * touch endpoint. Wire format and rules: docs/touch-trace.md.
 *
 * Three tasks share this module: Command_Task holds the lease (0x2D),
 * Touch_Task produces records after each game-facing publish, UsbTx_Task sends
 * them. UsbTx preempts Touch_Task, which preempts Command_Task, and a lower
 * task never runs inside a higher one's pass. So the ring and the checkpoint
 * staging only need their contents written before the index or flag that hands
 * them over (compiler barrier, single core), and the lease state that all
 * three read changes under a critical section.
 */

#include "touch_trace.h"

#if TOUCH_TRACE_ENABLE

#include "main.h"
#include "app_version.h"
#include "capsense_internal.h"
#include "capsense_sim.h"
#include "critical_section.h"
#include "firmware_header.h"
#include "input_snapshot.h"
#include <stddef.h>
#include <string.h>

/* Build identity from scripts/update_version.ps1 or the CI version step. A
 * CubeIDE build can keep an app_version.h from before they existed; CFG_ID
 * then says which values are missing instead of claiming a clean build. */
#ifdef FW_ALGO_HASH
#define TT_ID_FLAG_ALGO_HASH 0x04u
#else
#define FW_ALGO_HASH 0u
#define TT_ID_FLAG_ALGO_HASH 0u
#endif
#ifdef FW_DIRTY
#define TT_ID_FLAG_DIRTY_KNOWN 0x10u
#else
#define FW_DIRTY 0u
#define TT_ID_FLAG_DIRTY_KNOWN 0u
#endif
#define TT_ID_FLAG_DIRTY 0x01u
#define TT_ID_FLAG_SIM 0x02u
#define TT_ID_FLAG_VERSION_TRUNCATED 0x08u

#define TT_REPORT_ID 0x31u
#define TT_FAMILY_VERSION 0x01u
#define TT_MODE_TRACE 0x02u
#define TT_FORMAT 0x01u

#define TT_KIND_FRAME_A 0x10u
#define TT_KIND_FRAME_B 0x11u
#define TT_KIND_PUBLISH 0x12u
#define TT_KIND_CFG_ID 0x20u
#define TT_KIND_CFG_SHEET 0x21u
#define TT_KIND_CFG_THR_A 0x22u
#define TT_KIND_CFG_THR_B 0x23u
#define TT_KIND_CFG_CONST 0x24u
#define TT_KIND_STATUS 0x28u
#define TT_KIND_CHECKPOINT 0x30u

#define TT_FLAG_LEASE_FIRST 0x04u
#define TT_FLAG_CFG_PRECEDES 0x08u
#define TT_FLAG_CKPT_AFTER 0x10u
#define TT_FLAG_RECORDS_LOST 0x20u
#define TT_FLAG_SYNC 0x40u
#define TT_FLAG_SIM 0x80u

#define TT_LEASE_MS 3000u
#define TT_STATUS_PERIOD_MS 1000u
#define TT_MIN_CKPT_PERIOD 16u
#define TT_CFG_PERIOD_FRAMES 256u
#define TT_RING_SLOTS 8u
#define TT_CFG_RECORDS 5u
#define TT_FRAME_RECORDS 2u
#define TT_CKPT_SIZE 288u
#define TT_CKPT_PART_SIZE 48u
#define TT_CKPT_PARTS 6u
#define TT_PUBLISH_DELAY_MAX 0xFFFFu
#define TT_FNR_MASK 0x3FFFu	/* FN, LSOF, LCK; RXDM/RXDP (line state) masked */
#define TT_FNV_OFFSET 2166136261u
#define TT_FNV_PRIME 16777619u

#define TT_BARRIER() __asm volatile ("" ::: "memory")

enum {
	TT_SRC_NONE = 0u,
	TT_SRC_STATUS,
	TT_SRC_CKPT,
	TT_SRC_RING
};

enum {
	TT_CKPT_FREE = 0u,
	TT_CKPT_READY = 1u
};

_Static_assert(TT_CKPT_SIZE == (TT_CKPT_PARTS * TT_CKPT_PART_SIZE),
		"checkpoint parts must cover the payload exactly");
_Static_assert((TT_RING_SLOTS & (TT_RING_SLOTS - 1u)) == 0u,
		"ring indices are masked");

/* CFG_CONST: the algorithm constants in wire order. The offline replay checks
 * them against capsense_internal.h by these exact names, so the list names the
 * macros themselves, never copies of their values. */
#define TOUCH_TRACE_CONST_LIST(X) \
	X(CAPSENSE_BASELINE_VARIANCE_A) \
	X(CAPSENSE_BASELINE_VARIANCE_B) \
	X(CAPSENSE_BASELINE_VARIANCE_C) \
	X(CAPSENSE_BASELINE_VARIANCE_E) \
	X(CAPSENSE_BASELINE_COOLDOWN_FRAMES) \
	X(CAPSENSE_BASELINE_RISE_MARGIN) \
	X(CAPSENSE_BASELINE_RISE_NUMERATOR) \
	X(CAPSENSE_BASELINE_RISE_DENOMINATOR) \
	X(CAPSENSE_BASELINE_FALL_NUMERATOR) \
	X(CAPSENSE_BASELINE_FALL_DENOMINATOR) \
	X(CAPSENSE_TOUCH_ENTER_CONFIRM_SAMPLES) \
	X(CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES) \
	X(CAPSENSE_LONG_HOLD_RELEASE_CONFIRM_SAMPLES) \
	X(CAPSENSE_LONG_HOLD_PROTECT_DURATION) \
	X(CAPSENSE_POST_RELEASE_INHIBIT_FRAMES) \
	X(CAPSENSE_SHORT_RELEASE_NUMERATOR) \
	X(CAPSENSE_SHORT_RELEASE_DENOMINATOR) \
	X(CAPSENSE_DYNAMIC_FOLLOW_RISE_NUMERATOR) \
	X(CAPSENSE_DYNAMIC_FOLLOW_RISE_DENOMINATOR) \
	X(CAPSENSE_DYNAMIC_FOLLOW_FALL_NUMERATOR) \
	X(CAPSENSE_DYNAMIC_FOLLOW_FALL_DENOMINATOR) \
	X(CAPSENSE_DYNAMIC_FOLLOW_CAP_NUMERATOR) \
	X(CAPSENSE_DYNAMIC_FOLLOW_CAP_DENOMINATOR) \
	X(CAPSENSE_LINK_STALE_RELEASE_MS)

#define TOUCH_TRACE_CONST_ENTRY(name) (uint16_t)(name),

static const uint16_t touch_trace_constants[] = {
	TOUCH_TRACE_CONST_LIST(TOUCH_TRACE_CONST_ENTRY)
};

_Static_assert(sizeof(touch_trace_constants) == 48u, "CFG_CONST carries 24 x u16");

typedef struct {
	/* Lease: written by Command_Task, expiry latched by any reader; all
	 * accesses but single-word reads hold a critical section. */
	volatile uint32_t lease_deadline_ms;
	volatile uint32_t period_deadline_ms;
	volatile uint32_t boot_id;
	volatile uint8_t lease_armed;
	volatile uint8_t period_armed;
	volatile uint8_t period;
	volatile uint8_t lease_epoch;
	volatile uint8_t sync_request;	/* Command_Task -> Touch_Task */
	volatile uint8_t status_due;	/* Command_Task -> UsbTx_Task */

	/* Producer, Touch_Task. */
	uint32_t frame_seq;
	uint32_t config_hash;
	uint32_t ckpt_frame_seq;
	uint16_t frames_since_cfg;
	uint16_t frames_since_ckpt;
	uint16_t ring_drop_total;
	uint16_t ckpt_skipped_total;
	uint16_t frames_suppressed_total;
	uint8_t config_hash_valid;
	uint8_t config_epoch;
	uint8_t pub_epoch;
	uint8_t sync_pending;
	uint8_t records_lost;
	uint8_t high_water;
	uint8_t publish_marker_drop;
	volatile uint8_t ring_head;
	volatile uint8_t ckpt_state;

	/* Consumer, UsbTx_Task. */
	volatile uint8_t ring_tail;
	uint8_t ckpt_part;
	uint8_t trace_seq;
	uint8_t tx_source;
	uint32_t last_status_ms;
	uint32_t tx_status_ms;

	uint8_t ring[TT_RING_SLOTS][TOUCH_TRACE_REPORT_SIZE];
	uint8_t ckpt[TT_CKPT_SIZE];
	uint8_t tx[TOUCH_TRACE_REPORT_SIZE];
} touch_trace_state_t;

_Static_assert((offsetof(touch_trace_usb_counters_t, mode1_stale_after_trace) ==
		offsetof(touch_trace_usb_counters_t, trace_abort_total) + 4u) &&
		(offsetof(touch_trace_usb_counters_t, dropped_frames) ==
		offsetof(touch_trace_usb_counters_t, stale_drop_count) + 4u) &&
		(offsetof(touch_trace_state_t, frames_suppressed_total) ==
		offsetof(touch_trace_state_t, ckpt_skipped_total) + 2u),
		"STATUS copies these counters as blocks");

extern const FirmwareHeader_t fw_header;
extern const char VERSION[];

static touch_trace_state_t tt;

/* The wire is little-endian like the Cortex-M4, which also stores unaligned
 * words: a fixed-size memcpy compiles to one store, where the byte_pack.h
 * shifts take four (this module writes a few dozen fields). */
static inline void tt_put16(uint8_t *dst, uint16_t value)
{
	memcpy(dst, &value, sizeof(value));
}

static inline void tt_put32(uint8_t *dst, uint32_t value)
{
	memcpy(dst, &value, sizeof(value));
}

/* TIM2 is the HAL timebase: 1 MHz, update (and HAL_IncTick) every 1000
 * counts, NVIC priority 15. The loop retries whenever the tick moved while
 * the three registers were read. A caller that outranks TIM2 (UART4 RX, or
 * masked interrupts) can see the update pending with the tick not yet
 * incremented; a small count then belongs to the next millisecond. Residual
 * glitch, corrected offline: HAL_TIM_IRQHandler clears UIF before it calls
 * HAL_IncTick, and a stamp taken by a higher ISR in that window is 1000 us
 * early. Wraps every 2^32 us (71.6 min). */
uint32_t touch_trace_now_us(void)
{
	uint32_t ms;
	uint32_t count;
	uint32_t status;

	do {
		ms = uwTick;
		count = TIM2->CNT;
		status = TIM2->SR;
	} while (ms != uwTick);
	if (((status & TIM_SR_UIF) != 0u) && (count < 500u)) {
		ms++;
	}
	return (ms * 1000u) + count;
}

__attribute__((noinline))
static uint32_t tt_fnv1a(uint32_t hash, const uint8_t *data, uint32_t len)
{
	while (len-- != 0u) {
		hash ^= *data++;
		hash *= TT_FNV_PRIME;
	}
	return hash;
}

/* Tells the boots of one board apart (frame_seq and the epochs restart at
 * every boot). Seeded with the moment of the first lease, which a host
 * command decides; the retained words at 0x20007F00/0x20007F10 are not used. */
static uint32_t tt_make_boot_id(uint32_t now_ms)
{
	uint32_t seed[6];
	uint32_t hash;

	seed[0] = HAL_GetUIDw0();
	seed[1] = HAL_GetUIDw1();
	seed[2] = HAL_GetUIDw2();
	seed[3] = now_ms;
	seed[4] = TIM2->CNT;
	seed[5] = SysTick->VAL;
	hash = tt_fnv1a(TT_FNV_OFFSET, (const uint8_t *)seed, sizeof(seed));
	return (hash != 0u) ? hash : 1u;
}

/* Caller holds the critical section. Latched like the heartbeat hold
 * (serial_commands.c): an expired lease is disarmed at once, so its deadline
 * is never compared again after 2^31 ms. Pending sync requests die with it. */
static uint8_t tt_lease_live_locked(uint32_t now_ms)
{
	if (tt.lease_armed == 0u) {
		return 0u;
	}
	if ((int32_t)(tt.lease_deadline_ms - now_ms) > 0) {
		return 1u;
	}
	tt.lease_armed = 0u;
	tt.sync_request = 0u;
	tt.status_due = 0u;
	return 0u;
}

/* Caller holds the critical section. The stored preference counts only while
 * its own holder keeps refreshing it. */
static uint8_t tt_period_locked(uint32_t now_ms)
{
	if ((tt.period_armed != 0u) &&
			((int32_t)(tt.period_deadline_ms - now_ms) <= 0)) {
		tt.period_armed = 0u;
	}
	return (tt.period_armed != 0u) ? tt.period : 0u;
}

static uint8_t tt_lease_live(uint32_t now_ms)
{
	uint8_t live;
	uint32_t primask = critical_section_enter();

	live = tt_lease_live_locked(now_ms);
	critical_section_exit(primask);
	return live;
}

void touch_trace_lease_refresh(uint32_t now_ms, uint8_t ckpt_period,
		uint8_t sync_reason)
{
	uint32_t boot_id = tt.boot_id;
	uint32_t primask;

	if (boot_id == 0u) {
		boot_id = tt_make_boot_id(now_ms);
	}

	primask = critical_section_enter();
	tt.boot_id = boot_id;
	/* Start equals refresh, so a host heals the lease after an MCU reset or
	 * its own restart without knowing which one happened. */
	if (tt_lease_live_locked(now_ms) == 0u) {
		tt.lease_armed = 1u;
		tt.lease_epoch++;
		sync_reason |= TOUCH_TRACE_SYNC_LEASE_START;
	}
	tt.lease_deadline_ms = now_ms + TT_LEASE_MS;
	if (sync_reason != 0u) {
		tt.sync_request |= sync_reason;
		tt.status_due = 1u;
	}
	/* Smallest non-zero preference refreshed within the lease window: two
	 * holders with different periods do not flip the cadence back and forth,
	 * and the smaller one lapses 3 s after its holder left. */
	(void)tt_period_locked(now_ms);
	if (ckpt_period != 0u) {
		if (ckpt_period < TT_MIN_CKPT_PERIOD) {
			ckpt_period = TT_MIN_CKPT_PERIOD;
		}
		if ((tt.period_armed == 0u) || (ckpt_period <= tt.period)) {
			tt.period = ckpt_period;
			tt.period_armed = 1u;
			tt.period_deadline_ms = now_ms + TT_LEASE_MS;
		}
	}
	critical_section_exit(primask);
}

/* One lease for every host: a tool's stop ends it for all of them until the
 * next refresh (at most 1 s later). What is queued still drains. */
void touch_trace_lease_stop(void)
{
	uint32_t primask = critical_section_enter();

	tt.lease_armed = 0u;
	tt.sync_request = 0u;
	tt.status_due = 0u;
	critical_section_exit(primask);
}

static uint8_t tt_ring_count(void)
{
	return (uint8_t)(tt.ring_head - tt.ring_tail);
}

static uint8_t tt_ring_free(void)
{
	return (uint8_t)(TT_RING_SLOTS - tt_ring_count());
}

/* Out of line: three callers, and inlined copies cost flash for nothing. */
__attribute__((noinline))
static void tt_header(uint8_t *report, uint8_t kind, uint32_t frame_seq)
{
	memset(report, 0, TOUCH_TRACE_REPORT_SIZE);
	report[0] = TT_REPORT_ID;
	report[1] = TT_FAMILY_VERSION;
	report[2] = TT_MODE_TRACE;
	report[3] = kind;
	report[6] = TT_FORMAT;
	tt_put32(&report[8], frame_seq);
}

/* The slot at the head; the caller has checked there is room. */
static uint8_t *tt_ring_begin(uint8_t kind)
{
	uint8_t *report = tt.ring[tt.ring_head & (TT_RING_SLOTS - 1u)];

	tt_header(report, kind, tt.frame_seq);
	return report;
}

static void tt_ring_publish(void)
{
	uint8_t count;

	TT_BARRIER();
	tt.ring_head++;
	count = tt_ring_count();
	if (count > tt.high_water) {
		tt.high_water = count;
	}
}

/* Everything capsense_check() reads from flash. Command_Task, the only
 * writer (0x06/0x08), cannot run inside Touch_Task's pass, so this hash, and
 * a CFG built right after it, describe exactly what this frame used, even a
 * sheet whose flash write loop was preempted half way. */
static uint32_t tt_config_hash(void)
{
	uint32_t hash = tt_fnv1a(TT_FNV_OFFSET, Flash.touch_sheet,
			sizeof(Flash.touch_sheet));

	return tt_fnv1a(hash, (const uint8_t *)Flash.touch_threshold,
			sizeof(Flash.touch_threshold));
}

/* The five CFG records, all with this frame's frame_seq. u16 arrays are
 * copied as they sit in memory: the target is little-endian. */
static void tt_put_cfg(uint8_t sync_reason)
{
	uint8_t *report;
	uint8_t id_flags = TT_ID_FLAG_ALGO_HASH | TT_ID_FLAG_DIRTY_KNOWN;
	uint8_t i;

	if (FW_DIRTY != 0u) {
		id_flags |= TT_ID_FLAG_DIRTY;
	}
	if (capsense_sim_is_enabled() != 0u) {
		id_flags |= TT_ID_FLAG_SIM;
	}

	report = tt_ring_begin(TT_KIND_CFG_ID);
	/* A string initializer shorter than the 16-byte field leaves NULs. */
	memcpy(&report[16], fw_header.git_hash, 8u);
	report[24] = (uint8_t)fw_header.version_major;
	report[25] = (uint8_t)fw_header.version_minor;
	report[26] = (uint8_t)fw_header.version_patch;
	for (i = 0u; (i < 24u) && (VERSION[i] != '\0'); i++) {
		report[40u + i] = (uint8_t)VERSION[i];
	}
	if (VERSION[i] != '\0') {
		id_flags |= TT_ID_FLAG_VERSION_TRUNCATED;
	}
	report[27] = id_flags;
	/* patch_firmware.py writes the CRC into the image after linking; a plain
	 * load would be folded to the 0 of the initializer. */
	tt_put32(&report[28], *(const volatile uint32_t *)&fw_header.crc32);
	tt_put32(&report[32], (uint32_t)FW_ALGO_HASH);
	tt_put32(&report[36], tt.boot_id);
	tt_ring_publish();

	report = tt_ring_begin(TT_KIND_CFG_SHEET);
	memcpy(&report[16], Flash.touch_sheet, sizeof(Flash.touch_sheet));
	report[50] = tt.config_epoch;
	report[51] = tt.lease_epoch;
	report[52] = sync_reason;
	report[53] = capsense_protocol_version;
	report[54] = capsense_legacy_payload_offset;
	report[55] = (uint8_t)CAPSENSE_UART_PROTOCOL_HINT;
	tt_ring_publish();

	report = tt_ring_begin(TT_KIND_CFG_THR_A);
	memcpy(&report[16], &Flash.touch_threshold[0], 48u);
	tt_ring_publish();

	report = tt_ring_begin(TT_KIND_CFG_THR_B);
	memcpy(&report[16], &Flash.touch_threshold[24], 20u);
	report[36] = tt.config_epoch;
	tt_ring_publish();

	report = tt_ring_begin(TT_KIND_CFG_CONST);
	memcpy(&report[16], touch_trace_constants, sizeof(touch_trace_constants));
	tt_ring_publish();
}

/* State after this frame; UsbTx frees the staging after its last part. */
static void tt_capture_checkpoint(void)
{
	capsense_trace_export_state(tt.ckpt);
	tt.ckpt[TT_CKPT_SIZE - 1u] = tt.config_epoch;
	tt.ckpt_frame_seq = tt.frame_seq;
	TT_BARRIER();
	tt.ckpt_state = TT_CKPT_READY;
}

static void tt_put_frame(uint8_t flags, uint32_t now_us)
{
	uint8_t *report;
	uint32_t delay_us;

	report = tt_ring_begin(TT_KIND_FRAME_A);
	memcpy(&report[16], &Touch.data[0], 48u);
	tt_ring_publish();

	report = tt_ring_begin(TT_KIND_FRAME_B);
	memcpy(&report[16], &Touch.data[48], 20u);
	tt_put32(&report[36], capsense_published_frame_us);
	capsense_trace_pack_touch_status(&report[40]);
	delay_us = now_us - capsense_published_frame_us;
	tt_put16(&report[45], (uint16_t)((delay_us > TT_PUBLISH_DELAY_MAX) ?
			TT_PUBLISH_DELAY_MAX : delay_us));
	report[47] = capsense_reset_epoch;
	report[48] = capsense_stale_epoch;
	report[49] = tt.config_epoch;
	if (capsense_published_frame_sim != 0u) {
		flags |= TT_FLAG_SIM;
	}
	report[50] = (uint8_t)(flags | (capsense_protocol_version & 0x03u));
	tt_put16(&report[51], (uint16_t)capsense_published_isr_count);
	tt_put32(&report[53], input_snapshot_last_touch_seq());
	report[58] = tt.lease_epoch;
	tt_put16(&report[59], (uint16_t)tt.boot_id);
	report[61] = tt.pub_epoch;
	tt_ring_publish();
}

/* Touch_Task, right after the frame's game-facing publish. */
void touch_trace_on_frame(void)
{
	uint32_t now_us = touch_trace_now_us();
	uint32_t now_ms = HAL_GetTick();
	uint32_t hash;
	uint8_t period = 0u;
	uint8_t flags;
	uint8_t live;
	uint32_t primask;

	tt.frame_seq++;

	primask = critical_section_enter();
	live = tt_lease_live_locked(now_ms);
	if (live != 0u) {
		tt.sync_pending |= tt.sync_request;
		tt.sync_request = 0u;
		period = tt_period_locked(now_ms);
	}
	critical_section_exit(primask);
	if (live == 0u) {
		tt.sync_pending = 0u;
		tt.records_lost = 0u;
		return;
	}

	hash = tt_config_hash();
	if ((tt.config_hash_valid == 0u) || (hash != tt.config_hash)) {
		if (tt.config_hash_valid != 0u) {
			tt.config_epoch++;
			tt.sync_pending |= TOUCH_TRACE_SYNC_CONFIG;
		}
		tt.config_hash = hash;
		tt.config_hash_valid = 1u;
	}

	flags = (tt.records_lost != 0u) ? TT_FLAG_RECORDS_LOST : 0u;
	if (tt.sync_pending != 0u) {
		/* Record nothing until the records that make this frame a replay
		 * start fit: a checkpoint of it and, unless the lease already
		 * recorded this config, a CFG set of the same frame. A loss alone
		 * changes no config (that would have raised CONFIG as well), so it
		 * resumes with a checkpoint: a full sync point after every loss cost
		 * so many slots under overload that the next frame was lost again. */
		uint8_t full = (uint8_t)(tt.sync_pending != TOUCH_TRACE_SYNC_LOSS);

		if ((tt_ring_free() < ((full != 0u) ? TT_CFG_RECORDS : TT_FRAME_RECORDS)) ||
				(tt.ckpt_state != TT_CKPT_FREE)) {
			tt.frames_suppressed_total++;
			tt.records_lost = 1u;
			return;
		}
		if (full != 0u) {
			/* A loss can still be pending here: a config write or an op=2
			 * came before its resumption, or the lease lapsed and was
			 * re-armed between two frames. RECORDS_LOST on this frame
			 * already reports it; sync_reason names only what made this a
			 * full sync point, so bit 3 never goes on the wire. */
			tt_put_cfg((uint8_t)(tt.sync_pending &
					(uint8_t)~TOUCH_TRACE_SYNC_LOSS));
			flags |= TT_FLAG_SYNC | TT_FLAG_CFG_PRECEDES;
			if ((tt.sync_pending & TOUCH_TRACE_SYNC_LEASE_START) != 0u) {
				flags |= TT_FLAG_LEASE_FIRST;
			}
			tt.frames_since_cfg = 0u;
		}
		tt_capture_checkpoint();
		flags |= TT_FLAG_CKPT_AFTER;
		tt.sync_pending = 0u;
		tt.records_lost = 0u;
		tt.frames_since_ckpt = 0u;
		if (tt_ring_free() < TT_FRAME_RECORDS) {
			/* The checkpoint already holds this frame's outcome. */
			tt.frames_suppressed_total++;
			return;
		}
	} else {
		if (tt_ring_free() < TT_FRAME_RECORDS) {
			tt.ring_drop_total++;
			tt.records_lost = 1u;
			tt.sync_pending = TOUCH_TRACE_SYNC_LOSS;
			return;
		}
		if ((tt.frames_since_cfg >= TT_CFG_PERIOD_FRAMES) &&
				(tt_ring_free() >= (TT_CFG_RECORDS + TT_FRAME_RECORDS))) {
			tt_put_cfg(0u);
			flags |= TT_FLAG_CFG_PRECEDES;
			tt.frames_since_cfg = 0u;
		}
		if ((period != 0u) && (tt.frames_since_ckpt >= period)) {
			if (tt.ckpt_state == TT_CKPT_FREE) {
				tt_capture_checkpoint();
				flags |= TT_FLAG_CKPT_AFTER;
				tt.frames_since_ckpt = 0u;
			} else {
				tt.ckpt_skipped_total++;
			}
		}
		tt.records_lost = 0u;
	}

	tt_put_frame(flags, now_us);
	tt.frames_since_cfg++;
	tt.frames_since_ckpt++;
}

/* Touch_Task, after a touch publish that carries no PSoC frame: the stale
 * branch (link went offline) or a link reset. No algorithm state the next
 * frame's epochs do not show changes here, so it is not a sync point. */
void touch_trace_on_nonframe_publish(uint8_t reason)
{
	uint8_t *report;

	tt.pub_epoch++;
	if (tt_lease_live(HAL_GetTick()) == 0u) {
		return;
	}
	if (tt_ring_free() == 0u) {
		tt.publish_marker_drop++;
		return;
	}
	report = tt_ring_begin(TT_KIND_PUBLISH);
	report[16] = reason;
	report[17] = tt.pub_epoch;
	tt_put32(&report[18], input_snapshot_last_touch_seq());
	capsense_trace_pack_touch_status(&report[22]);
	tt_put32(&report[27], touch_trace_now_us());
	report[31] = capsense_reset_epoch;
	report[32] = capsense_stale_epoch;
	tt_ring_publish();
}

static uint8_t tt_status_due(uint32_t now_ms)
{
	if (tt_lease_live(now_ms) == 0u) {
		return 0u;
	}
	return (uint8_t)((tt.status_due != 0u) ||
			((uint32_t)(now_ms - tt.last_status_ms) >= TT_STATUS_PERIOD_MS));
}

uint8_t touch_trace_backlog(uint32_t now_ms)
{
	uint8_t backlog = tt_ring_count();

	if (tt.ckpt_state == TT_CKPT_READY) {
		backlog = (uint8_t)(backlog + (TT_CKPT_PARTS - tt.ckpt_part));
	}
	return (uint8_t)(backlog + tt_status_due(now_ms));
}

static void tt_build_status(uint8_t *report, uint32_t now_ms,
		const touch_trace_usb_counters_t *usb)
{
	uint8_t period;
	uint8_t link = 0u;
	uint32_t primask = critical_section_enter();

	period = tt_period_locked(now_ms);
	critical_section_exit(primask);

	if (capsense_protocol_version != 0u) {
		link = 0x02u;
		if ((capsense_last_good_frame_tick != 0u) &&
				((uint32_t)(now_ms - capsense_last_good_frame_tick) <
				CAPSENSE_LINK_STALE_RELEASE_MS)) {
			link |= 0x01u;
		}
	}

	tt_header(report, TT_KIND_STATUS, tt.frame_seq);
	tt_put32(&report[16], now_ms);
	tt_put32(&report[20], capsense_frame_counter);
	tt_put16(&report[24], tt.ring_drop_total);
	/* 26..31 and 36..41 are the two halves of the counter struct, 32..35 the
	 * two adjacent producer counters, in wire order (asserted below). */
	memcpy(&report[26], &usb->trace_abort_total, 6u);
	memcpy(&report[32], &tt.ckpt_skipped_total, 4u);
	memcpy(&report[36], &usb->stale_drop_count, 6u);
	tt_put32(&report[42], tt.boot_id);
	tt_put32(&report[46], input_snapshot_last_touch_seq());
	report[50] = capsense_reset_epoch;
	report[51] = capsense_stale_epoch;
	report[52] = tt.pub_epoch;
	report[53] = tt.config_epoch;
	report[54] = tt.lease_epoch;
	report[55] = period;
	report[56] = tt.high_water;
	report[57] = (uint8_t)(((tt.sync_pending | tt.sync_request) != 0u) ? 1u : 0u);
	report[58] = tt.publish_marker_drop;
	report[59] = link;
}

/* UsbTx_Task. Order: STATUS when due, then the staged checkpoint while the
 * ring is less than half full, then the ring. Checkpoint first frees the
 * staging a sync point waits for; but strictly first, the 11 reports of a
 * sync point (5 CFG + 6 checkpoint parts) held the ring back so long that the
 * next frame found no room, which raised the next sync point: from 100 fps
 * on nothing but sync points was recorded. With the ring served first once
 * half full, frames keep fitting; a loss (ring input faster than the slots)
 * suppresses frames, the ring drains, and the checkpoint gets its turn. The
 * host orders nothing: every record carries its frame_seq. The returned
 * report stays valid until the next call. */
uint8_t *touch_trace_prepare_send(uint8_t game_path,
		const touch_trace_usb_counters_t *usb)
{
	uint32_t now_ms = HAL_GetTick();
	uint8_t *report;
	uint8_t source;

	if (tt_status_due(now_ms) != 0u) {
		report = tt.tx;
		tt_build_status(report, now_ms, usb);
		tt.tx_status_ms = now_ms;
		source = TT_SRC_STATUS;
	} else if ((tt.ckpt_state == TT_CKPT_READY) &&
			(tt_ring_count() < (TT_RING_SLOTS / 2u))) {
		TT_BARRIER();
		report = tt.tx;
		tt_header(report, (uint8_t)(TT_KIND_CHECKPOINT + tt.ckpt_part),
				tt.ckpt_frame_seq);
		memcpy(&report[16], &tt.ckpt[tt.ckpt_part * TT_CKPT_PART_SIZE],
				TT_CKPT_PART_SIZE);
		source = TT_SRC_CKPT;
	} else if (tt_ring_count() != 0u) {
		TT_BARRIER();
		report = tt.ring[tt.ring_tail & (TT_RING_SLOTS - 1u)];
		source = TT_SRC_RING;
	} else {
		return NULL;
	}

	/* Uncommitted: a submit the endpoint refuses is retried with the same
	 * value, so trace_seq gaps only ever mean lost reports. */
	report[4] = tt.trace_seq;
	if (report[3] == TT_KIND_FRAME_B) {
		report[57] = game_path;
		tt_put16(&report[62], (uint16_t)(USB->FNR & TT_FNR_MASK));
	}
	tt_put32(&report[12], touch_trace_now_us());
	tt.tx_source = source;
	return report;
}

/* UsbTx_Task, after the endpoint accepted the report prepare_send returned.
 * USB_EPStartXfer has already copied it into packet memory, so its slot can
 * be reused at once. Command_Task cannot run between the two calls, so a
 * STATUS request it raises is never cleared unsent. */
void touch_trace_report_sent(void)
{
	tt.trace_seq++;
	if (tt.tx_source == TT_SRC_STATUS) {
		tt.status_due = 0u;
		tt.last_status_ms = tt.tx_status_ms;
	} else if (tt.tx_source == TT_SRC_CKPT) {
		tt.ckpt_part++;
		if (tt.ckpt_part >= TT_CKPT_PARTS) {
			tt.ckpt_part = 0u;
			TT_BARRIER();
			tt.ckpt_state = TT_CKPT_FREE;
		}
	} else if (tt.tx_source == TT_SRC_RING) {
		TT_BARRIER();
		tt.ring_tail++;
	}
	tt.tx_source = TT_SRC_NONE;
}

#endif /* TOUCH_TRACE_ENABLE */
