/* Host replay of the real touch decision, Core/Src/capsense_core.c.
 *
 * tools/touch_trace/replay.py splices the module (includes stripped, the one
 * float expression rewritten to an exact host emulation of the target's fused
 * multiply-add) at the marker below and passes every numeric constant of
 * capsense_internal.h as a -D define, so the header itself is never spliced and
 * a what-if can override one constant by its exact name.
 *
 * The program reads a binary op stream on stdin and writes binary results on
 * stdout, so a whole song runs in one process:
 *   'C' thr[34] u16 LE, sheet[34] u8  set Flash.touch_threshold/touch_sheet
 *   'K' state[288]                    load a firmware CHECKPOINT
 *   'R'                               capsense_reset_runtime_state()
 *   'S'                               link-stale handling, last frame exactly
 *                                     CAPSENSE_LINK_STALE_RELEASE_MS old, so it
 *                                     always fires: the tool sends it only
 *                                     where it decided the link stalled
 *   'F' raw[34] u16 LE                publish one frame: capsense_check(),
 *                                     writes the 5-byte packed touch bits
 *   'D'                               writes the 288-byte state (the firmware's
 *                                     capsense_trace_export_state() when the
 *                                     module has it, else the local copy)
 *   'L'                               writes the 288-byte state, local copy
 * The 288-byte layout is the CHECKPOINT payload of the trace wire format:
 *   0   baseline[34] u16   68  freeze[34] u16 (all physical channels)
 *   136 16 x {state, enter_confirm, release_confirm, rearm_confirm,
 *             baseline_cooldown u8, duration u16, peak_envelope u16}
 *   280 touch_status packed LSB-first   285 reset, stale, config epoch
 * Only the replay needs 'K': the hold arrays are file-static in the firmware,
 * which is why the import lives here, after the splice. */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#define CAPSENSE_CHANNEL_COUNT 34u
#define INPUT_SNAPSHOT_TOUCH_CHANNEL_COUNT 34u
#define INPUT_LINK_FLAG_ONLINE 0x01u
#define INPUT_LINK_FLAG_ERROR_RECENT 0x02u
#ifndef TOUCH_TRACE_PUB_STALE
#define TOUCH_TRACE_PUB_STALE 1u
#endif
#ifndef TOUCH_TRACE_PUB_RESET
#define TOUCH_TRACE_PUB_RESET 2u
#endif

typedef union {
	uint8_t data[68];
	struct {
		uint16_t channel_raw[34];
	};
} packet_capsense_t;
/* Only the fields capsense_core.c touches; the rest of the firmware structs is
 * UART and debug bookkeeping the decision never reads. */
typedef struct {
	uint8_t protocol_version;
	uint8_t legacy_payload_offset;
	uint32_t rx_failure_streak;
} capsense_uart_stats_t;
typedef struct {
	uint32_t unused[8];
} capsense_debug_stats_t;
typedef enum {
	CAPSENSE_HOLD_STATE_IDLE = 0,
	CAPSENSE_HOLD_STATE_ACTIVE = 1,
	CAPSENSE_HOLD_STATE_RELEASE_CONFIRM = 2
} capsense_hold_state_t;
typedef struct {
	uint32_t last_good_tick;
	uint32_t last_error_tick;
	uint8_t protocol_version;
	uint8_t flags;
} input_link_state_t;
static struct {
	uint16_t touch_threshold[34];
	uint8_t touch_sheet[34];
} Flash;

static uint32_t replay_tick = 1u;
static uint32_t HAL_GetTick(void) { return replay_tick; }
static void osDelay(uint32_t ms) { (void)ms; }
static void input_snapshot_publish_touch(const uint16_t *strength, const uint8_t *touch_status,
		const input_link_state_t *link, uint32_t tick_ms)
{
	(void)strength; (void)touch_status; (void)link; (void)tick_ms;
}
static void capsense_sim_reset(uint32_t now) { (void)now; }
static void capsense_uart_stream_reset(void) {}
static void Board_TouchResetLine_Set(uint8_t level) { (void)level; }
static uint8_t capsense_restart_uart4_rx(void) { return 1u; }
static void capsense_request_link_reset(void) {}
static void touch_trace_on_nonframe_publish(uint8_t reason) { (void)reason; }

/* capsense_internal.h / capsense.h prototypes: the module calls some of its own
 * functions before defining them. */
uint8_t capsense_channel_for_logical(uint8_t logical_index);
uint8_t capsense_hold_index_for_logical(uint8_t logical_index);
uint16_t capsense_release_threshold(uint16_t enter_threshold);
void capsense_init(void);
void capsense_check(void);
uint8_t capsense_handle_link_stale(uint32_t now);
void capsense_input_snapshot_publish(void);
void capsense_on_boot_button(void);

/* FIRMWARE_MODULE */

#define REPLAY_STATE_SIZE 288u
#define REPLAY_HOLD_BASE 136u
#define REPLAY_HOLD_SIZE 9u
#define REPLAY_BITS_BASE 280u
#define REPLAY_EPOCH_BASE 285u

/* Epochs are counted here, not read from the module: the firmware keeps the
 * config epoch outside capsense_core.c. The tool compares epochs through the
 * FRAME records, never through a state dump. */
static uint8_t replay_epoch[3];

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static void replay_pack_bits(uint8_t *dst)
{
	memset(dst, 0, 5);
	for (uint8_t i = 0; i < CAPSENSE_CHANNEL_COUNT; i++) {
		if (capsense_touch_status[i] != 0u) {
			dst[i / 8u] |= (uint8_t)(1u << (i % 8u));
		}
	}
}

static void replay_export_local(uint8_t *out)
{
	memset(out, 0, REPLAY_STATE_SIZE);
	for (uint8_t i = 0; i < CAPSENSE_CHANNEL_COUNT; i++) {
		put16(out + 2u * i, capsense_baseline[i]);
		put16(out + 68u + 2u * i, capsense_freeze[i]);
	}
	for (uint8_t h = 0; h < 16u; h++) {
		uint8_t *p = out + REPLAY_HOLD_BASE + REPLAY_HOLD_SIZE * h;
		p[0] = capsense_hold_state[h];
		p[1] = capsense_hold_enter_confirm[h];
		p[2] = capsense_hold_release_confirm[h];
		p[3] = capsense_hold_rearm_confirm[h];
		p[4] = capsense_hold_baseline_cooldown[h];
		put16(p + 5, capsense_hold_duration[h]);
		put16(p + 7, capsense_hold_peak_envelope[h]);
	}
	replay_pack_bits(out + REPLAY_BITS_BASE);
	memcpy(out + REPLAY_EPOCH_BASE, replay_epoch, sizeof(replay_epoch));
}

/* The inverse of the export. hold_release_level is recomputed at the top of
 * every frame and hold_prev_raw is never read, so neither is in the state;
 * clearing them keeps a loaded state identical however it was reached. */
static void replay_import(const uint8_t *in)
{
	for (uint8_t i = 0; i < CAPSENSE_CHANNEL_COUNT; i++) {
		capsense_baseline[i] = get16(in + 2u * i);
		capsense_freeze[i] = get16(in + 68u + 2u * i);
		capsense_touch_status[i] = (uint8_t)((in[REPLAY_BITS_BASE + i / 8u] >> (i % 8u)) & 1u);
	}
	for (uint8_t h = 0; h < 16u; h++) {
		const uint8_t *p = in + REPLAY_HOLD_BASE + REPLAY_HOLD_SIZE * h;
		capsense_hold_state[h] = p[0];
		capsense_hold_enter_confirm[h] = p[1];
		capsense_hold_release_confirm[h] = p[2];
		capsense_hold_rearm_confirm[h] = p[3];
		capsense_hold_baseline_cooldown[h] = p[4];
		capsense_hold_duration[h] = get16(p + 5);
		capsense_hold_peak_envelope[h] = get16(p + 7);
		capsense_hold_release_level[h] = 0u;
		capsense_hold_prev_raw[h] = 0u;
	}
	memcpy(replay_epoch, in + REPLAY_EPOCH_BASE, sizeof(replay_epoch));
}

static void replay_export(uint8_t *out)
{
#if defined(REPLAY_HAVE_FW_EXPORT)
	capsense_trace_export_state(out);
	memcpy(out + REPLAY_EPOCH_BASE, replay_epoch, sizeof(replay_epoch));
#else
	replay_export_local(out);
#endif
}

static int read_exact(void *dst, size_t n)
{
	return fread(dst, 1, n, stdin) == n;
}

int main(void)
{
	static uint8_t outbuf[1u << 20];
	uint8_t buf[REPLAY_STATE_SIZE];
	int op;

#ifdef _WIN32
	_setmode(_fileno(stdin), _O_BINARY);
	_setmode(_fileno(stdout), _O_BINARY);
#endif
	setvbuf(stdout, (char *)outbuf, _IOFBF, sizeof(outbuf));
	while ((op = getchar()) != EOF) {
		switch (op) {
		case 'C': {
			uint8_t sheet[34];
			uint16_t thr[34];
			if (!read_exact(buf, 68) || !read_exact(sheet, 34)) goto truncated;
			for (uint8_t i = 0; i < 34u; i++) {
				thr[i] = get16(buf + 2u * i);
				if (sheet[i] >= CAPSENSE_CHANNEL_COUNT) {
					fprintf(stderr, "sheet[%u]=%u is not a channel\n", i, sheet[i]);
					return 2;
				}
			}
			if (memcmp(thr, Flash.touch_threshold, sizeof(thr)) != 0 ||
					memcmp(sheet, Flash.touch_sheet, sizeof(sheet)) != 0) {
				replay_epoch[2]++;
			}
			memcpy(Flash.touch_threshold, thr, sizeof(thr));
			memcpy(Flash.touch_sheet, sheet, sizeof(sheet));
			break;
		}
		case 'K':
			if (!read_exact(buf, REPLAY_STATE_SIZE)) goto truncated;
			replay_import(buf);
			break;
		case 'R':
			capsense_reset_runtime_state();
			replay_epoch[0]++;
			break;
		case 'S': {
			uint8_t touched = 0;
			for (uint8_t i = 0; i < CAPSENSE_CHANNEL_COUNT; i++) touched |= capsense_touch_status[i];
			capsense_last_good_frame_tick = replay_tick;
			replay_tick += CAPSENSE_LINK_STALE_RELEASE_MS;
			(void)capsense_handle_link_stale(replay_tick);
			if (touched) replay_epoch[1]++;
			break;
		}
		case 'F':
			if (!read_exact(buf, 68)) goto truncated;
			for (uint8_t i = 0; i < 34u; i++) Touch.channel_raw[i] = get16(buf + 2u * i);
			capsense_check();
			replay_pack_bits(buf);
			fwrite(buf, 1, 5, stdout);
			break;
		case 'D':
			replay_export(buf);
			fwrite(buf, 1, REPLAY_STATE_SIZE, stdout);
			break;
		case 'L':
			replay_export_local(buf);
			fwrite(buf, 1, REPLAY_STATE_SIZE, stdout);
			break;
		default:
			fprintf(stderr, "unknown op 0x%02x\n", op);
			return 2;
		}
	}
	fflush(stdout);
	return 0;
truncated:
	fprintf(stderr, "op '%c' truncated\n", op);
	return 3;
}
