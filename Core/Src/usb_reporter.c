/*
 * usb_reporter.c
 *
 * Centralized USB report scheduling.
 */

#include "usb_reporter.h"

#include "FreeRTOS.h"
#include "capsense_sim.h"
#include "critical_section.h"
#include "input_snapshot.h"
#include "queue.h"
#include "serial_reports.h"
#include "serial_protocol.h"
#include "byte_pack.h"
#include "task.h"
#include "touch_trace.h"
#include "usbd_cdc_acm_if.h"
#include "usbd_desc.h"
#include "usbd_hid_custom_if.h"
#include "usbd_hid_keyboard.h"
#include "usbd_hid_touch_if.h"
#include "usbd_hid_vendor_if.h"
#include <string.h>

#define USB_REPORTER_CDC_HIGH_QUEUE_LENGTH 8u
#define USB_REPORTER_CDC_LOW_QUEUE_LENGTH 8u
#define USB_REPORTER_CDC_PACKET_SIZE 64u
#define USB_REPORTER_CUSTOM_QUEUE_LENGTH 8u
#define USB_REPORTER_CUSTOM_REPORT_SIZE 24u
#define USB_REPORTER_VENDOR_QUEUE_LENGTH 8u
#define USB_REPORTER_VENDOR_REPORT_SIZE 64u
#define USB_REPORTER_KEYBOARD_REPORT_SIZE 14u
#define USB_REPORTER_CDC_LIVE_INTERVAL_MS 2u
#define USB_REPORTER_CDC_RETRY_GIVEUP_MS 50u
/* A program that holds the COM port open collects the 2 ms live stream
 * continuously; one that closed it collects nothing (usbser stops polling and
 * the in-flight watchdog flushes each frame). Well above the stream period and
 * the 50 ms give-up, short enough to see a game exit promptly. */
#define USB_REPORTER_CDC_READER_WINDOW_MS 500u
/* If a HID IN transfer is submitted but its DataIn completion never arrives
 * (bus reset / re-enumeration / peripheral fault), the endpoint's in_ready gate
 * would otherwise stay 0 forever and wedge the report path. Force-recover after
 * this long in flight. Well above the ~1ms normal completion time. */
#define USB_REPORTER_HID_RETRY_GIVEUP_MS 50u

#define USB_TOUCH_REPORT_INTERVAL_MS 5u
#define USB_TOUCH_REPORT_STALE_PENDING_MS 15u
#define USB_TOUCH_REPORT_SIZE 64u
#define USB_TOUCH_REPORT_VALUES_PER_PART 17u
#define USB_TOUCH_REPORT_PART_COUNT 2u
#define USB_TOUCH_REPORT_MODE_DELTA16_LOGICAL 0x01u
#define USB_TOUCH_REPORT_FLAG_DELTA 0x01u
#define USB_TOUCH_REPORT_FLAG_LOGICAL_ORDER 0x02u
#define USB_TOUCH_REPORT_FLAG_TOUCH_BITS_VALID 0x04u
/* Touch trace reports (mode 2) take only slots of the 5 ms mode-1 window
 * that mode 1 leaves idle: part 0 goes at elapsed 0, part 1 normally at 1.
 * On the millisecond pass clock, slot 2 serves any backlog and slot 3 only a
 * backlog this deep (sync points, checkpoints, PSoC rates above ~100 fps):
 * the pass drifts across the host's polls, and a report armed at 3 and
 * collected a pass late delays the next part 0. Building with LAST_SLOT_MS 2
 * gives up slot 3 (~90 fps of trace at most). With SOF-placed passes every
 * report is collected before the next pass, so slots 2, 3 and 4 all serve any
 * backlog (600 reports/s); only a poll the host itself skips right after slot
 * 4 still delays part 0, by one frame. */
#ifndef USB_TOUCH_TRACE_LAST_SLOT_MS
#define USB_TOUCH_TRACE_LAST_SLOT_MS 3u
#endif
#define USB_TOUCH_TRACE_SLOT3_MIN_BACKLOG 3u
#define USB_TOUCH_TRACE_SYNCED_LAST_SLOT 4u
/* SOF-placed passes: every this many, the share of MI_05 / MI_01 reports that
 * a pass found still waiting from the previous one is judged; above a quarter
 * (with enough reports to judge), the passes sit where the host polls and move
 * on (usb_sof_sync_next_position). A well-placed pass misses only the polls
 * the host skips. */
#define USB_REPORTER_PASS_WINDOW 1024u
#define USB_REPORTER_PASS_MIN_CHECKED 64u

typedef struct {
	uint16_t len;
	uint32_t enqueue_tick;
	uint8_t data[USB_REPORTER_CDC_PACKET_SIZE];
} usb_reporter_cdc_packet_t;

typedef struct {
	uint16_t len;
	uint8_t data[USB_REPORTER_CUSTOM_REPORT_SIZE];
} usb_reporter_custom_packet_t;

typedef struct {
	uint16_t len;
	uint8_t data[USB_REPORTER_VENDOR_REPORT_SIZE];
} usb_reporter_vendor_packet_t;

typedef struct {
	uint8_t pending;
	uint8_t live_packet;
	uint8_t high_packet;	/* from the high queue: replies, echoes, events */
	uint16_t len;
	uint32_t enqueue_tick;
	uint32_t retry_count;
	uint8_t data[USB_REPORTER_CDC_PACKET_SIZE];
} usb_reporter_cdc_endpoint_t;

typedef struct {
	uint8_t pending;
	uint16_t len;
	uint8_t data[USB_REPORTER_CUSTOM_REPORT_SIZE];
} usb_reporter_custom_endpoint_t;

typedef struct {
	uint8_t pending;
	uint16_t len;
	uint8_t data[USB_REPORTER_VENDOR_REPORT_SIZE];
} usb_reporter_vendor_endpoint_t;

typedef struct {
	input_snapshot_t active_snapshot;
	uint8_t active_stream_sequence;
	uint8_t frame_pending;
	uint8_t part_index;
	uint32_t last_frame_start_tick;
	uint32_t last_frame_start_slot;
	uint32_t pending_frame_start_tick;
	uint16_t dropped_frames;
	uint8_t report_buffer[USB_TOUCH_REPORT_SIZE];
} usb_reporter_touch_endpoint_t;

/* The UsbTx pass clock. The mode-1 window and the trace slots count it: USB
 * frames while the passes are SOF-placed (usb_sof_sync.c), HAL milliseconds
 * otherwise, as before (without usb_reporter_pass_begin it equals the HAL
 * tick). Each pass adds the frames, or milliseconds, since the previous one.
 * The rest checks that what a SOF-placed pass submitted to MI_05 and MI_01 was
 * collected before the next pass. UsbTx task only. */
typedef struct {
	uint32_t slot;
	uint32_t frame;			/* SOF count of the last pass, if synced */
	uint32_t tick;			/* HAL tick of the last pass */
	uint32_t next_frame;
	uint8_t synced;			/* the last (current, in service) pass */
	uint8_t next_synced;
	uint8_t given;			/* pass_begin ran for the coming pass */
	uint8_t position;
	uint8_t touch_submitted;	/* in the last pass */
	uint8_t custom_submitted;
	uint16_t window_passes;
	uint16_t window_checked;
	uint16_t window_missed;
	uint16_t missed_total;
} usb_reporter_pass_t;

/* Software gate of one HID IN endpoint. The UsbTx task lowers `ready` right
 * before a submit; the DataIn completion ISR raises it again. `armed` and
 * `start_tick` drive the in-flight watchdog. `armed` is a flag of its own
 * because HAL tick 0 (boot, 32-bit wrap) is a valid submission time and must
 * not double as the "idle" marker. The ISR rewrites all three at any instant,
 * so the task may only judge them through one masked snapshot - see
 * usb_in_gate_watchdog_expired(). */
typedef struct {
	volatile uint8_t ready;
	volatile uint8_t armed;
	volatile uint32_t start_tick;
} usb_in_gate_t;

extern USBD_HandleTypeDef hUsbDevice;

static QueueHandle_t cdc_high_queue = NULL;
static QueueHandle_t cdc_low_queue = NULL;
static QueueHandle_t custom_hid_queue = NULL;
static QueueHandle_t vendor_hid_queue = NULL;
static usb_cdc_tx_stats_t cdc_stats = {0};
static usb_touch_hid_stats_t touch_hid_stats = {0};
static usb_reporter_cdc_endpoint_t cdc_ep = {0};
static usb_reporter_cdc_packet_t cdc_live_latest = {0};
static uint8_t cdc_live_latest_pending = 0u;
static usb_reporter_custom_endpoint_t custom_ep = {0};
static usb_reporter_vendor_endpoint_t vendor_ep = {0};
static usb_reporter_touch_endpoint_t touch_ep = {0};
static usb_reporter_pass_t pass = {0};
static uint8_t last_keyboard_report[USB_REPORTER_KEYBOARD_REPORT_SIZE] = {0};
static uint8_t last_keyboard_report_valid = 0u;
static volatile uint8_t cdc_in_ready = 1u;
/* Separate the CDC watchdog state from the timestamp because HAL tick 0 is a
 * valid submission time. The watchdog also covers a class-level TxState BUSY
 * that was not accompanied by a reporter-owned in-flight marker. */
static volatile uint8_t cdc_in_watchdog_armed = 0u;
static volatile uint32_t cdc_in_flight_start_tick = 0u;
/* What the CDC transfer in flight (cdc_in_ready == 0) carries: a high-queue
 * packet. Lets usb_reporter_reply_pending() tell a reply still on the wire from
 * a live frame. Written by the UsbTx task right before each submit. */
static volatile uint8_t cdc_in_flight_high = 0u;
/* Last CDC IN completion, see usb_reporter_cdc_reader_active(). Stored by the
 * completion ISR, read as one pair with the ISR masked. */
static volatile uint32_t cdc_reader_last_tick = 0u;
static volatile uint8_t cdc_reader_seen = 0u;
static uint32_t cdc_live_last_enqueue_tick = 0u;
/* Transport the command being dispatched came in on; its reply goes back the
 * same way (serial_cdc_tx_enqueue_high). Command_Task stores it before each
 * dispatch and is the only task that emits command replies. */
static uint8_t reply_transport = SERIAL_COMMAND_TRANSPORT_VENDOR_HID;
static usb_in_gate_t custom_hid_gate = {1u, 0u, 0u};
static usb_in_gate_t vendor_hid_gate = {1u, 0u, 0u};
static usb_in_gate_t keyboard_hid_gate = {1u, 0u, 0u};
static usb_in_gate_t touch_hid_gate = {1u, 0u, 0u};
/* Successful in-flight watchdog aborts. Incremented by the UsbTx task only. The
 * host's stats-reset commands zero their endpoint's counter from another task;
 * a reset racing an increment can at worst be lost, like the stats beside it. */
static usb_reporter_watchdog_stats_t watchdog_stats = {0};
static volatile uint8_t usb_bus_reset_pending = 0u;
#if TOUCH_TRACE_ENABLE
/* The touch trace shares the touch endpoint with mode 1. All three are UsbTx
 * task state: whether the last touch submit was a trace report (set at
 * submit, cleared by a mode-1 submit and by the recovery paths), whether this
 * pass left a trace slot, and the counters that keep trace traffic out of the
 * mode-1 statistics. */
static uint8_t touch_inflight_is_trace = 0u;
static uint8_t touch_trace_slot_ok = 0u;
static touch_trace_usb_counters_t touch_trace_usb = {0};
#endif

/* Pure expiry decision. It takes plain values so it can only ever see the one
 * consistent snapshot its caller took, never a second load of ISR-written
 * state. Unsigned subtraction keeps the elapsed time right across the 32-bit
 * tick wrap and for a transfer submitted at tick 0. */
static uint8_t usb_in_flight_expired(uint8_t ready, uint8_t armed,
		uint32_t start_tick, uint32_t now, uint32_t timeout_ms)
{
	if ((ready != 0u) || (armed == 0u)) {
		return 0u;
	}
	return (uint8_t)((uint32_t)(now - start_tick) >= timeout_ms);
}

/* In-flight watchdog decision for one HID gate. Testing the volatiles one by
 * one let a DataIn completion land between two loads: ready was seen as 0, the
 * ISR then zeroed the tick, and the elapsed time was computed against 0 - so a
 * transfer that had just completed normally was aborted (touch: dropped frame
 * and a lost part; keyboard: report invalidated and resent). Copy the gate once
 * with the ISR masked and decide from the copy only.
 * Residual race, left in on purpose: a completion can still land after the
 * snapshot and before the abort, but only for a transfer that had already been
 * pending for the whole timeout, and aborting that one is the intended
 * recovery. */
static uint8_t usb_in_gate_watchdog_expired(const usb_in_gate_t *gate,
		uint32_t now)
{
	uint8_t ready;
	uint8_t armed;
	uint32_t start_tick;
	uint32_t primask = critical_section_enter();

	ready = gate->ready;
	armed = gate->armed;
	start_tick = gate->start_tick;
	critical_section_exit(primask);

	return usb_in_flight_expired(ready, armed, start_tick, now,
			USB_REPORTER_HID_RETRY_GIVEUP_MS);
}

/* Arm the gate and its watchdog as one step so the completion ISR can never
 * observe (or overwrite) a half-armed gate; ready=0 with armed=0 would be a
 * wedge the watchdog cannot see. Must run BEFORE the submit: a very fast DataIn
 * interrupt may complete before the send function returns, and post-submit
 * arming would then overwrite the callback's ready=1 and strand the endpoint. */
static void usb_in_gate_arm(usb_in_gate_t *gate, uint32_t now)
{
	uint32_t primask = critical_section_enter();

	gate->ready = 0u;
	gate->armed = 1u;
	gate->start_tick = now;
	critical_section_exit(primask);
}

/* Return the gate to idle: completion ISR, failed submit, successful abort and
 * the reset paths. Every one of them must also disarm the watchdog, otherwise
 * a stale armed flag outlives the transfer it was timing. Task and ISR store
 * the same values here, so the task side needs no masking. */
static void usb_in_gate_set_idle(usb_in_gate_t *gate)
{
	gate->ready = 1u;
	gate->armed = 0u;
	gate->start_tick = 0u;
}

static uint8_t usb_reporter_cdc_enqueue(QueueHandle_t queue,
		const uint8_t *buf, uint16_t len)
{
	usb_reporter_cdc_packet_t packet;
	BaseType_t result;

	if ((queue == NULL) || (buf == NULL) || (len == 0u) ||
			(len > sizeof(packet.data))) {
		return 0u;
	}

	packet.len = len;
	packet.enqueue_tick = HAL_GetTick();
	memcpy(packet.data, buf, len);

	result = xQueueSend(queue, &packet, 0);
	if (queue == cdc_high_queue) {
		if (result == pdPASS) {
			cdc_stats.high_enqueued_count++;
		} else {
			cdc_stats.high_drop_count++;
		}
	} else if (queue == cdc_low_queue) {
		if (result == pdPASS) {
			cdc_stats.low_enqueued_count++;
		} else {
			cdc_stats.low_drop_count++;
		}
	}

	return (uint8_t)(result == pdPASS);
}

static uint8_t usb_reporter_cdc_dequeue(usb_reporter_cdc_endpoint_t *ep)
{
	usb_reporter_cdc_packet_t packet;
	uint8_t high = 0u;

	if (ep == NULL) {
		return 0u;
	}

	if ((cdc_high_queue != NULL) &&
			(xQueueReceive(cdc_high_queue, &packet, 0) == pdPASS)) {
		/* high priority wins */
		high = 1u;
	} else if ((cdc_low_queue != NULL) &&
			(xQueueReceive(cdc_low_queue, &packet, 0) == pdPASS)) {
		/* low priority follows */
	} else {
		return 0u;
	}

	ep->pending = 1u;
	ep->live_packet = 0u;
	ep->high_packet = high;
	ep->len = packet.len;
	ep->enqueue_tick = packet.enqueue_tick;
	ep->retry_count = 0u;
	memcpy(ep->data, packet.data, packet.len);
	return 1u;
}

static uint8_t usb_reporter_cdc_dequeue_live_latest(
		usb_reporter_cdc_endpoint_t *ep)
{
	if ((ep == NULL) || (cdc_live_latest_pending == 0u)) {
		return 0u;
	}

	ep->pending = 1u;
	ep->live_packet = 1u;
	ep->high_packet = 0u;
	ep->len = cdc_live_latest.len;
	ep->enqueue_tick = cdc_live_latest.enqueue_tick;
	ep->retry_count = 0u;
	memcpy(ep->data, cdc_live_latest.data, cdc_live_latest.len);
	cdc_live_latest_pending = 0u;
	return 1u;
}

static uint8_t usb_reporter_cdc_high_waiting(void)
{
	return ((cdc_high_queue != NULL) &&
			(uxQueueMessagesWaiting(cdc_high_queue) > 0u)) ? 1u : 0u;
}

static uint8_t usb_reporter_cdc_update_live_latest(const uint8_t *buf,
		uint16_t len)
{
	uint32_t now;

	if ((buf == NULL) || (len == 0u) ||
			(len > sizeof(cdc_live_latest.data))) {
		return 0u;
	}

	now = HAL_GetTick();
	cdc_stats.low_enqueued_count++;

	if ((cdc_ep.pending != 0u) && (cdc_ep.live_packet != 0u)) {
		cdc_stats.low_drop_count++;
		cdc_ep.len = len;
		/* Refresh the payload, but preserve the age/retry history of the
		 * outstanding endpoint work. Otherwise the 2 ms STAT stream can keep
		 * moving enqueue_tick forward forever and prevent the 50 ms give-up path
		 * from ever maturing while the transport remains unavailable. */
		memcpy(cdc_ep.data, buf, len);
		return 1u;
	}

	if (cdc_live_latest_pending != 0u) {
		cdc_stats.low_drop_count++;
	}
	cdc_live_latest.len = len;
	cdc_live_latest.enqueue_tick = now;
	memcpy(cdc_live_latest.data, buf, len);
	cdc_live_latest_pending = 1u;
	return 1u;
}

static void usb_reporter_cdc_record_giveup(uint32_t now)
{
	uint32_t tx_latency_ms = now - cdc_ep.enqueue_tick;

	cdc_stats.tx_giveup_count++;
	cdc_stats.last_tx_latency_ms = tx_latency_ms;
	cdc_stats.last_retry_count = cdc_ep.retry_count;
	if (tx_latency_ms > cdc_stats.max_tx_latency_ms) {
		cdc_stats.max_tx_latency_ms = tx_latency_ms;
	}
	if (cdc_ep.retry_count > cdc_stats.max_retry_count) {
		cdc_stats.max_retry_count = cdc_ep.retry_count;
	}
}

static uint8_t usb_reporter_cdc_recover_in_stall(uint32_t now,
		uint32_t start_tick)
{
	/* start_tick is the caller's snapshot. Re-reading the volatile here could
	 * pick up the 0 a racing completion just stored and record a latency of
	 * roughly the uptime in max_tx_latency_ms. */
	uint32_t tx_latency_ms = now - start_tick;

	/* CDC_AbortTx serializes the flush with all other USB IN submissions. Do
	 * not re-arm the software gate when that guard is busy or the flush fails;
	 * the watchdog remains armed and retries on the next service pass. */
	if (CDC_AbortTx(0u) != (uint8_t)USBD_OK) {
		return 0u;
	}

	watchdog_stats.cdc_abort_count++;
	cdc_stats.tx_giveup_count++;
	cdc_stats.last_tx_latency_ms = tx_latency_ms;
	cdc_stats.last_retry_count = cdc_ep.retry_count;
	if (tx_latency_ms > cdc_stats.max_tx_latency_ms) {
		cdc_stats.max_tx_latency_ms = tx_latency_ms;
	}
	if (cdc_ep.retry_count > cdc_stats.max_retry_count) {
		cdc_stats.max_retry_count = cdc_ep.retry_count;
	}
	cdc_in_ready = 1u;
	cdc_in_watchdog_armed = 0u;
	cdc_in_flight_start_tick = 0u;
	cdc_ep.retry_count = 0u;
	return 1u;
}

static uint8_t usb_reporter_cdc_transport_ready(uint32_t now)
{
	uint8_t class_ready;
	uint8_t in_ready;
	uint8_t armed;
	uint32_t start_tick;
	uint32_t primask;

	/* An unconfigured device is unavailable, not a wedged endpoint. Leave the
	 * watchdog disarmed until enumeration completes so unplug time is not
	 * reported as repeated TX recovery failures. */
	if (hUsbDevice.dev_state != USBD_STATE_CONFIGURED) {
		cdc_in_ready = 1u;
		cdc_in_watchdog_armed = 0u;
		cdc_in_flight_start_tick = 0u;
		return 0u;
	}

	class_ready = CDC_TransmitReady(0u);

	/* One masked snapshot, same reason as usb_in_gate_watchdog_expired(): the
	 * completion ISR clears armed and start_tick together, and separate loads
	 * let it slip in between, pairing a stale "armed" with start_tick 0. That
	 * reported a normally completed transfer as a stall (bogus tx_giveup_count
	 * and a flush of an idle endpoint). Decide from the locals only. */
	primask = critical_section_enter();
	in_ready = cdc_in_ready;
	armed = cdc_in_watchdog_armed;
	start_tick = cdc_in_flight_start_tick;
	critical_section_exit(primask);

	if ((in_ready != 0u) && (class_ready != 0u)) {
		/* A completion may have raced with an observed BUSY state. Clear any
		 * stale orphan-busy timer before the next submission. */
		cdc_in_watchdog_armed = 0u;
		cdc_in_flight_start_tick = 0u;
		return 1u;
	}

	if (armed == 0u) {
		/* Cover both a reporter-owned transfer and a class TxState that is BUSY
		 * without a matching software marker. Armed is stored first: a
		 * completion between the two stores then leaves the watchdog disarmed
		 * (re-armed next pass) instead of armed against start_tick 0. */
		cdc_in_watchdog_armed = 1u;
		cdc_in_flight_start_tick = now;
		return 0u;
	}

	/* The gate is known not-ready here (software marker or class BUSY), so
	 * only the armed timer decides. */
	if (usb_in_flight_expired(0u, armed, start_tick, now,
			USB_REPORTER_CDC_RETRY_GIVEUP_MS) == 0u) {
		return 0u;
	}
	if (usb_reporter_cdc_recover_in_stall(now, start_tick) == 0u) {
		return 0u;
	}

	return CDC_TransmitReady(0u);
}

static void usb_reporter_cdc_service_endpoint(void)
{
	uint8_t tx_result;
	uint32_t now;
	uint32_t tx_latency_ms;

	if ((cdc_ep.pending != 0u) && (cdc_ep.live_packet != 0u) &&
			(usb_reporter_cdc_high_waiting() != 0u)) {
		cdc_stats.low_drop_count++;
		memset(&cdc_ep, 0, sizeof(cdc_ep));
	}
	if (cdc_ep.pending == 0u) {
		(void)usb_reporter_cdc_dequeue(&cdc_ep);
	}
	if (cdc_ep.pending == 0u) {
		(void)usb_reporter_cdc_dequeue_live_latest(&cdc_ep);
	}
	if (cdc_ep.pending == 0u) {
		return;
	}

	now = HAL_GetTick();
	if (usb_reporter_cdc_transport_ready(now) == 0u) {
		cdc_stats.tx_busy_retry_count++;
		cdc_ep.retry_count++;
		return;
	}

	/* Arm before submitting. A fast DataIn interrupt can complete after the
	 * class marks TxState BUSY but before CDC_Transmit returns. Post-submit
	 * arming would overwrite the callback's ready notification and freeze the
	 * STAT stream until the in-flight watchdog gives up: a 50 ms hole in the
	 * touch stream each time (what v1.4.0..v1.6.0 did). */
	now = HAL_GetTick();
	cdc_in_flight_high = cdc_ep.high_packet;
	cdc_in_ready = 0u;
	cdc_in_watchdog_armed = 1u;
	cdc_in_flight_start_tick = now;
	tx_result = CDC_Transmit(0u, cdc_ep.data, cdc_ep.len);
	if (tx_result == (uint8_t)USBD_OK) {
		now = HAL_GetTick();
		tx_latency_ms = now - cdc_ep.enqueue_tick;
		cdc_stats.tx_ok_count++;
		cdc_stats.last_tx_latency_ms = tx_latency_ms;
		cdc_stats.last_retry_count = cdc_ep.retry_count;
		if (tx_latency_ms > cdc_stats.max_tx_latency_ms) {
			cdc_stats.max_tx_latency_ms = tx_latency_ms;
		}
		if (cdc_ep.retry_count > cdc_stats.max_retry_count) {
			cdc_stats.max_retry_count = cdc_ep.retry_count;
		}
		memset(&cdc_ep, 0, sizeof(cdc_ep));
		return;
	}

	/* No transfer was accepted, so cancel the pre-armed reporter state. */
	cdc_in_ready = 1u;
	cdc_in_watchdog_armed = 0u;
	cdc_in_flight_start_tick = 0u;
	cdc_ep.retry_count++;
	if (tx_result == (uint8_t)USBD_BUSY) {
		cdc_stats.tx_busy_retry_count++;
	} else {
		cdc_stats.tx_fail_retry_count++;
	}

	now = HAL_GetTick();
	if ((uint32_t)(now - cdc_ep.enqueue_tick) >=
			USB_REPORTER_CDC_RETRY_GIVEUP_MS) {
		usb_reporter_cdc_record_giveup(now);
		memset(&cdc_ep, 0, sizeof(cdc_ep));
	}
}

static void usb_reporter_maybe_enqueue_cdc_live(uint8_t debug_flag,
		uint8_t debug_stream_mode, uint8_t cdc_heartbeat_active,
		uint8_t touch_scan_enabled, uint8_t benchmark_quiet)
{
	input_snapshot_t snapshot;
	uint8_t report[14] = {0};
	uint8_t report_len = 0u;
	uint8_t binary_stream;
	uint32_t now;

	if ((debug_flag != 0u) || (benchmark_quiet != 0u)) {
		return;
	}
	/* A heartbeat says that some host wants IO mode; on its own it does not say
	 * who reads the COM port (the Rust IO DLL sends it over vendor HID and never
	 * opens the port). {STAT} does say it: a game that opened the port itself
	 * parses "(.......)" frames there and nothing else. Letting the heartbeat
	 * pick the frame (every release since v1.3.0 made vendor HID a command
	 * transport) switched that port to FF 01 frames for as long as heartbeats
	 * kept coming, and the game lost touch. So the binary frame is for a port
	 * nobody enabled touch scan on AND whose owner heartbeats on it: the CDC IO
	 * DLLs. A vendor HID heartbeat alone fed FF 01 to a game that had the port
	 * open but had not sent {STAT} yet: its whole {RSET} {HALT} ratio/sensitivity
	 * handshake, and again after every {HALT}. */
	binary_stream = (uint8_t)((cdc_heartbeat_active != 0u) &&
			(touch_scan_enabled == 0u));
	if ((binary_stream == 0u) &&
			((touch_scan_enabled == 0u) ||
			(debug_stream_mode == SERIAL_DEBUG_STREAM_MODE_RAW_34))) {
		return;
	}
	now = HAL_GetTick();
	if ((uint32_t)(now - cdc_live_last_enqueue_tick) <
			USB_REPORTER_CDC_LIVE_INTERVAL_MS) {
		return;
	}
	if (input_snapshot_get_latest(&snapshot) == 0u) {
		return;
	}

	if (binary_stream != 0u) {
		if (serial_reports_build_live_state_frame(SERIAL_CMD_AUTO_SCAN,
				&snapshot, report, &report_len) != 0u) {
			if (usb_reporter_cdc_update_live_latest(report, report_len) != 0u) {
				cdc_live_last_enqueue_tick = now;
			}
		}
	} else if ((touch_scan_enabled != 0u) &&
			(debug_stream_mode != SERIAL_DEBUG_STREAM_MODE_RAW_34)) {
		uint8_t touch_report[9] = {0};
		if (serial_reports_build_touch_scan_frame(&snapshot,
				touch_report, &report_len) != 0u) {
			if (usb_reporter_cdc_update_live_latest(touch_report,
					report_len) != 0u) {
				cdc_live_last_enqueue_tick = now;
			}
		}
	}
}

static void usb_reporter_custom_service_endpoint(void)
{
	usb_reporter_custom_packet_t packet;
	uint8_t status;
	uint32_t now = HAL_GetTick();

	/* In-flight watchdog: a lost DataIn completion (bus reset / re-enumeration /
	 * peripheral fault) strands custom_hid_gate.ready at 0, and the class BUSY
	 * state with it, freezing the whole button+touch path permanently. Recover:
	 * flush the endpoint, reset the class state, re-arm the gate. Mirrors the CDC
	 * in-flight recovery; this is the endpoint that carries gameplay input. */
	if (usb_in_gate_watchdog_expired(&custom_hid_gate, now) != 0u) {
		/* Re-arm ONLY on a successful abort. If the tx guard is momentarily held
		 * (abort returns BUSY) the class is still BUSY; keep the watchdog armed
		 * so it retries next cycle instead of disarming itself and leaving the
		 * endpoint wedged. */
		if (mai2_hid_custom_abort() == (uint8_t)USBD_OK) {
			usb_in_gate_set_idle(&custom_hid_gate);
			watchdog_stats.custom_abort_count++;
		}
	}

	if (custom_ep.pending == 0u) {
		if ((custom_hid_queue == NULL) ||
				(xQueueReceive(custom_hid_queue, &packet, 0) != pdPASS)) {
			return;
		}
		custom_ep.pending = 1u;
		custom_ep.len = packet.len;
		memcpy(custom_ep.data, packet.data, packet.len);
	}
	/* A single load of ready is enough for the submit gate: only the ISR raises
	 * it, so a stale 0 merely costs one service pass. */
	if ((custom_hid_gate.ready == 0u) || (mai2_hid_custom_ready() == 0u)) {
		return;
	}

	/* Arm the software gate before submitting (see usb_in_gate_arm). */
	usb_in_gate_arm(&custom_hid_gate, now);
	status = mai2_hid_custom_send_report(custom_ep.data, custom_ep.len);
	if (status == (uint8_t)USBD_OK) {
		memset(&custom_ep, 0, sizeof(custom_ep));
		pass.custom_submitted = 1u;
	} else {
		/* No transfer was accepted, so cancel the pre-armed gate. */
		usb_in_gate_set_idle(&custom_hid_gate);
	}
}

static void usb_reporter_vendor_service_endpoint(void)
{
	usb_reporter_vendor_packet_t packet;
	uint8_t status;
	uint32_t now = HAL_GetTick();

	/* In-flight watchdog (see custom endpoint): recover a stranded vendor gate so
	 * the command-reply channel does not freeze after a lost DataIn completion. */
	if (usb_in_gate_watchdog_expired(&vendor_hid_gate, now) != 0u) {
		/* Re-arm only on a successful abort (see custom endpoint). */
		if (mai2_hid_vendor_abort() == (uint8_t)USBD_OK) {
			usb_in_gate_set_idle(&vendor_hid_gate);
			watchdog_stats.vendor_abort_count++;
		}
	}

	if (vendor_ep.pending == 0u) {
		if ((vendor_hid_queue == NULL) ||
				(xQueueReceive(vendor_hid_queue, &packet, 0) != pdPASS)) {
			return;
		}
		vendor_ep.pending = 1u;
		vendor_ep.len = packet.len;
		memcpy(vendor_ep.data, packet.data, packet.len);
	}
	if ((vendor_hid_gate.ready == 0u) || (mai2_hid_vendor_ready() == 0u)) {
		return;
	}

	usb_in_gate_arm(&vendor_hid_gate, now);
	status = mai2_hid_vendor_send_report(vendor_ep.data, vendor_ep.len);
	if (status == (uint8_t)USBD_OK) {
		memset(&vendor_ep, 0, sizeof(vendor_ep));
	} else {
		usb_in_gate_set_idle(&vendor_hid_gate);
	}
}

static void usb_reporter_maybe_enqueue_custom_buttons(uint8_t debug_flag,
		uint8_t debug_stream_mode)
{
	/* Continuous sequence counter; intentionally free-runs across logical
	 * resets. usb_reporter_reset() cannot reach this function-local static, so
	 * it is never cleared and simply wraps at 16 bits. */
	static uint16_t sequence = 0u;
	input_snapshot_t snapshot;
	uint8_t report[USB_REPORTER_CUSTOM_REPORT_SIZE] = {0};

	if ((debug_flag != 0u) &&
			(debug_stream_mode == SERIAL_DEBUG_STREAM_MODE_RAW_34)) {
		return;
	}
	if (input_snapshot_get_latest(&snapshot) == 0u) {
		return;
	}
	/* Always report the current button state (continuous). A fresh frame is
	 * enqueued only once the previous one has been collected by the host: the
	 * IN-complete callback clears custom_ep.pending and drains the queue, so
	 * this gate (queue empty AND no transfer in flight) keeps at most one
	 * custom-button frame outstanding. No stale backlog builds, and the other
	 * custom reports that share this endpoint are not starved. */
	if ((custom_hid_queue == NULL) ||
			(uxQueueMessagesWaiting(custom_hid_queue) != 0u) ||
			(custom_ep.pending != 0u)) {
		return;
	}

	report[0] = snapshot.button_bits[0];
	report[1] = snapshot.button_bits[1];
	put_u16le(&report[2], sequence);
	/* Piggyback the 34-channel touch bitmap in the reserved bytes so a host can
	 * take touch from this high-rate input report instead of the separate touch
	 * HID stream. report[4..9) = touch_bits[5]; [9..24) remain reserved. */
	memcpy(&report[4], snapshot.touch_bits, INPUT_SNAPSHOT_TOUCH_BITS_SIZE);
	if (usb_reporter_custom_hid_enqueue(report, sizeof(report)) != 0u) {
		sequence++;
	}
}

/* Keyboard HID usages per controller role, one slot per button: the 8 ring
 * buttons (button_bits[0]), then button_bits[1] bits 0-5. The keys are the
 * defaults of segatools' built-in mai2io/aimeio, so a board works in direct
 * mode (no IO DLL) without a [button] section in segatools.ini:
 *  - 1P rings W E D C X Z A Q (p1Btn1-8);
 *  - 2P rings keypad 8 9 6 3 2 1 4 7 (p2Btn1-8 = VK_NUMPAD8 ...); up to
 *    v1.6.2-beta.3 a 2P board sent the 1P keys. Windows turns keypad usages
 *    into VK_NUMPADx only while NumLock is on; with it off they arrive as
 *    arrows/Home/End/PgUp/PgDn and mai2io sees no button;
 *  - slots 8-13 are the same on both boards, because there the pin, not the
 *    board, names the input (the button_bits[1] contract in
 *    docs/communication-commands.md). PC4 F1, PB0 F2, PB1 F3 and PB2 Enter:
 *    test/service/coin ([io4]) and card scan ([aime] scan) exist once per
 *    cabinet. PB10 is 1P SELECT '3' (usage 0x20, p1Btn9) and PB11 2P SELECT
 *    keypad '*' (usage 0x55 -> scan code 0x37 -> VK_MULTIPLY, p2Btn9 since
 *    segatools b923320; not one of the keys NumLock translates), so a board
 *    wired with both Selects gives each player theirs. Up to v1.6.2-beta.3
 *    PB10/PB11 sent F5/F6, which nothing in segatools reads.
 * The ring keys and F1 F2 F3 Enter of row 0 are the bytes every board sent
 * before (button.c keyboard_sheet). */
static const uint8_t keyboard_keymap[2][USB_REPORTER_KEYBOARD_REPORT_SIZE] = {
	{ 0x1A,0x08,0x07,0x06,0x1B,0x1D,0x04,0x14,0x3A,0x3B,0x3C,0x28,0x20,0x55 },
	{ 0x60,0x61,0x5E,0x5B,0x5A,0x59,0x5C,0x5F,0x3A,0x3B,0x3C,0x28,0x20,0x55 }
};

static void usb_reporter_build_keyboard_report(const input_snapshot_t *snapshot,
		uint8_t heartbeat_active, uint8_t role, uint8_t *report)
{
	/* One map for the whole report, picked from the caller's single read of the
	 * role: a report never mixes 1P and 2P keys. */
	const uint8_t *keymap = keyboard_keymap[(role == 2u) ? 1u : 0u];

	memset(report, 0, USB_REPORTER_KEYBOARD_REPORT_SIZE);
	if ((snapshot == NULL) || (report == NULL)) {
		return;
	}

	if (heartbeat_active == 0u) {
		for (uint8_t i = 0u; i < 8u; i++) {
			report[i] = ((snapshot->button_bits[0] & (uint8_t)(1u << i)) != 0u) ?
					keymap[i] : 0u;
		}
		for (uint8_t i = 0u; i < 6u; i++) {
			report[i + 8u] = ((snapshot->button_bits[1] & (uint8_t)(1u << i)) != 0u) ?
					keymap[i + 8u] : 0u;
		}
	} else {
		report[11] = ((snapshot->button_bits[1] & (uint8_t)(1u << 3u)) != 0u) ?
				keymap[11] : 0u;
	}
}

static void usb_reporter_keyboard_service(uint8_t heartbeat_active)
{
	input_snapshot_t snapshot;
	uint8_t report[USB_REPORTER_KEYBOARD_REPORT_SIZE] = {0};
	uint8_t status;
	uint32_t now = HAL_GetTick();

	/* In-flight watchdog (see custom endpoint): recover a stranded keyboard gate
	 * after a lost DataIn completion. Runs before every early return below. */
	if (usb_in_gate_watchdog_expired(&keyboard_hid_gate, now) != 0u) {
		/* Re-arm only after a successful abort (see custom endpoint). If the tx
		 * guard is held we issue no abort and leave the watchdog armed to retry. */
		if (UsbTxGuard_Take(0u) != 0u) {
			uint8_t abort_status = USBD_HID_Keyboard_AbortIn(&hUsbDevice);
			UsbTxGuard_Give();
			if (abort_status == (uint8_t)USBD_OK) {
				usb_in_gate_set_idle(&keyboard_hid_gate);
				watchdog_stats.keyboard_abort_count++;
				last_keyboard_report_valid = 0u;
			}
		}
	}

	if (capsense_sim_is_enabled() != 0u) {
		memset(last_keyboard_report, 0, sizeof(last_keyboard_report));
		last_keyboard_report_valid = 0u;
		usb_in_gate_set_idle(&keyboard_hid_gate);
		return;
	}

	if (input_snapshot_get_latest(&snapshot) == 0u) {
		return;
	}

	/* The key map follows the role the host enumerated, the one that picked
	 * PID 52A5/52A6 (usbd_desc.c). main.c sets it from Flash before USB starts;
	 * only SET_CONTROLLER_ROLE (0x1B) changes it, at most 100 ms before the reset
	 * that re-enumerates the board. Not `player`: the game's {L..}/{R..} touch
	 * commands overwrite that one. */
	usb_reporter_build_keyboard_report(&snapshot, heartbeat_active,
			USBD_GetControllerRole(), report);
	if ((last_keyboard_report_valid != 0u) &&
			(memcmp(last_keyboard_report, report, sizeof(report)) == 0)) {
		return;
	}
	if ((keyboard_hid_gate.ready == 0u) ||
			(USBD_HID_Keyboard_IsReady(&hUsbDevice) == 0u)) {
		return;
	}
	if (UsbTxGuard_Take(0u) == 0u) {
		return;
	}
	usb_in_gate_arm(&keyboard_hid_gate, now);
	status = USBD_HID_Keybaord_SendReport(&hUsbDevice, report, sizeof(report));
	UsbTxGuard_Give();
	if (status == (uint8_t)USBD_OK) {
		memcpy(last_keyboard_report, report, sizeof(report));
		last_keyboard_report_valid = 1u;
	} else {
		usb_in_gate_set_idle(&keyboard_hid_gate);
	}
}

static void usb_reporter_touch_drop_pending(void)
{
	touch_ep.frame_pending = 0u;
	touch_ep.part_index = 0u;
	touch_ep.dropped_frames++;
	touch_hid_stats.dropped_frames = touch_ep.dropped_frames;
}

static void usb_reporter_touch_build_part(void)
{
	uint8_t first_logical = (uint8_t)(touch_ep.part_index *
			USB_TOUCH_REPORT_VALUES_PER_PART);
	uint8_t value_count = USB_TOUCH_REPORT_VALUES_PER_PART;

	if ((uint8_t)(first_logical + value_count) > INPUT_SNAPSHOT_TOUCH_CHANNEL_COUNT) {
		value_count = (uint8_t)(INPUT_SNAPSHOT_TOUCH_CHANNEL_COUNT - first_logical);
	}

	memset(touch_ep.report_buffer, 0, sizeof(touch_ep.report_buffer));
	touch_ep.report_buffer[0] = TOUCH_HID_REPORT_ID;
	touch_ep.report_buffer[1] = 1u;
	touch_ep.report_buffer[2] = USB_TOUCH_REPORT_MODE_DELTA16_LOGICAL;
	touch_ep.report_buffer[3] = touch_ep.active_stream_sequence;
	touch_ep.report_buffer[4] = touch_ep.part_index;
	touch_ep.report_buffer[5] = USB_TOUCH_REPORT_PART_COUNT;
	touch_ep.report_buffer[6] = first_logical;
	touch_ep.report_buffer[7] = value_count;
	put_u32le(&touch_ep.report_buffer[8], touch_ep.active_snapshot.tick_ms);
	touch_ep.report_buffer[12] = USB_TOUCH_REPORT_FLAG_DELTA |
			USB_TOUCH_REPORT_FLAG_LOGICAL_ORDER |
			USB_TOUCH_REPORT_FLAG_TOUCH_BITS_VALID;
	touch_ep.report_buffer[13] = touch_ep.active_snapshot.link.flags;
	touch_ep.report_buffer[14] = touch_ep.active_snapshot.link.protocol_version;

	for (uint8_t i = 0u; i < value_count; i++) {
		uint16_t value = touch_ep.active_snapshot.touch_strength[first_logical + i];
		put_u16le(&touch_ep.report_buffer[16u + (i * 2u)], value);
	}

	memcpy(&touch_ep.report_buffer[50], touch_ep.active_snapshot.touch_bits,
			INPUT_SNAPSHOT_TOUCH_BITS_SIZE);
	put_u16le(&touch_ep.report_buffer[55], (uint16_t)touch_ep.dropped_frames);
	put_u32le(&touch_ep.report_buffer[57], touch_ep.active_snapshot.seq);
	put_u16le(&touch_ep.report_buffer[61], (uint16_t)touch_hid_stats.last_frame_interval_ms);
}

static uint8_t usb_reporter_touch_try_send_part(void)
{
	uint8_t status;
	uint32_t part_latency_ms;

	if (touch_ep.frame_pending == 0u) {
		return 0u;
	}
	if ((touch_hid_gate.ready == 0u) || (mai2_hid_touch_ready() == 0u)) {
		touch_hid_stats.not_ready_retry_count++;
#if TOUCH_TRACE_ENABLE
		if (touch_inflight_is_trace != 0u) {
			touch_trace_usb.mode1_deferred_total++;
		}
#endif
		return 0u;
	}

	usb_reporter_touch_build_part();
	usb_in_gate_arm(&touch_hid_gate, HAL_GetTick());
	status = mai2_hid_touch_send_report(touch_ep.report_buffer,
			sizeof(touch_ep.report_buffer));
	if (status == (uint8_t)USBD_OK) {
#if TOUCH_TRACE_ENABLE
		touch_inflight_is_trace = 0u;
#endif
		pass.touch_submitted = 1u;
		part_latency_ms = HAL_GetTick() - touch_ep.pending_frame_start_tick;
		touch_hid_stats.part_send_ok_count++;
		touch_hid_stats.last_part_latency_ms = part_latency_ms;
		if (part_latency_ms > touch_hid_stats.max_part_latency_ms) {
			touch_hid_stats.max_part_latency_ms = part_latency_ms;
		}
		touch_ep.part_index++;
		if (touch_ep.part_index >= USB_TOUCH_REPORT_PART_COUNT) {
			touch_ep.frame_pending = 0u;
			touch_ep.part_index = 0u;
			touch_ep.active_stream_sequence++;
		}
		return 1u;
	}

	usb_in_gate_set_idle(&touch_hid_gate);

	if (status == (uint8_t)USBD_BUSY) {
		touch_hid_stats.busy_retry_count++;
		return 0u;
	}

	touch_hid_stats.send_fail_count++;
	usb_reporter_touch_drop_pending();

	return 0u;
}

#if TOUCH_TRACE_ENABLE
/* Called only in a pass that sent no mode-1 part, inside the 5 ms window;
 * elapsed is on the pass clock. */
static uint8_t usb_reporter_touch_trace_slot_open(uint32_t elapsed, uint32_t now)
{
	if (pass.synced != 0u) {
		if ((elapsed < 2u) || (elapsed > USB_TOUCH_TRACE_SYNCED_LAST_SLOT)) {
			return 0u;
		}
		return (uint8_t)(touch_trace_backlog(now) != 0u);
	}
	if (elapsed == 2u) {
		return (uint8_t)(touch_trace_backlog(now) != 0u);
	}
	if ((elapsed == 3u) && (USB_TOUCH_TRACE_LAST_SLOT_MS >= 3u)) {
		return (uint8_t)(touch_trace_backlog(now) >=
				USB_TOUCH_TRACE_SLOT3_MIN_BACKLOG);
	}
	return 0u;
}

/* Last step of a UsbTx pass, so no MI_01, vendor or CDC submit of the same
 * pass waits for it. A refused submit commits nothing: the report, and its
 * trace_seq, go again at the next open slot. Out of line: inlined into
 * usb_reporter_service() it cost 64 bytes of flash. */
__attribute__((noinline))
static void usb_reporter_touch_trace_submit(uint8_t game_path)
{
	uint8_t *report;
	uint8_t status;

	if ((touch_hid_gate.ready == 0u) || (mai2_hid_touch_ready() == 0u)) {
		return;
	}
	touch_trace_usb.stale_drop_count = (uint16_t)touch_hid_stats.stale_drop_count;
	touch_trace_usb.touch_abort_count = (uint16_t)watchdog_stats.touch_abort_count;
	touch_trace_usb.dropped_frames = touch_ep.dropped_frames;
	touch_trace_usb.missed_collections = pass.missed_total;
	touch_trace_usb.pass_flags = (uint8_t)(pass.synced | (pass.position << 1));
	report = touch_trace_prepare_send(game_path, &touch_trace_usb);
	if (report == NULL) {
		return;
	}

	usb_in_gate_arm(&touch_hid_gate, HAL_GetTick());
	touch_inflight_is_trace = 1u;
	status = mai2_hid_touch_send_report(report, TOUCH_TRACE_REPORT_SIZE);
	if (status == (uint8_t)USBD_OK) {
		pass.touch_submitted = 1u;
		touch_trace_report_sent();
		return;
	}
	usb_in_gate_set_idle(&touch_hid_gate);
	touch_inflight_is_trace = 0u;
}
#endif

static void usb_reporter_touch_service(void)
{
	uint32_t now = HAL_GetTick();
	uint32_t elapsed = pass.slot - touch_ep.last_frame_start_slot;
#if TOUCH_TRACE_ENABLE
	uint8_t mode1_sent = 0u;
	/* As the pass began: the abort below clears the flag, and the part it lets
	 * out can go with a frame that the stuck trace report already made stale. */
	uint8_t trace_held_touch = touch_inflight_is_trace;

	touch_trace_slot_ok = 0u;
#endif

	/* In-flight watchdog (see custom endpoint). Re-arm only on a successful
	 * abort; a BUSY abort leaves the watchdog armed for the next pass. */
	if (usb_in_gate_watchdog_expired(&touch_hid_gate, now) != 0u) {
		if (mai2_hid_touch_abort() == (uint8_t)USBD_OK) {
			usb_in_gate_set_idle(&touch_hid_gate);
#if TOUCH_TRACE_ENABLE
			/* A stuck trace report is no mode-1 loss: nothing of a mode-1
			 * frame was submitted after it (a pending frame is still at part
			 * 0), and the 15 ms stale rule already counted the mode-1 frames
			 * it held up. */
			if (touch_inflight_is_trace != 0u) {
				touch_inflight_is_trace = 0u;
				touch_trace_usb.trace_abort_total++;
			} else
#endif
			{
				watchdog_stats.touch_abort_count++;
				/* part_index advances on submit. A missing completion means the
				 * host may have an incomplete multipart frame, so discard it and
				 * begin a fresh frame instead of resuming at the next part. */
				if (touch_ep.frame_pending != 0u) {
					usb_reporter_touch_drop_pending();
				} else {
					touch_ep.dropped_frames++;
					touch_hid_stats.dropped_frames = touch_ep.dropped_frames;
				}
			}
		}
	}

	if (touch_ep.frame_pending != 0u) {
#if TOUCH_TRACE_ENABLE
		mode1_sent = usb_reporter_touch_try_send_part();
#else
		(void)usb_reporter_touch_try_send_part();
#endif
		if (touch_ep.frame_pending != 0u) {
			if ((uint32_t)(now - touch_ep.pending_frame_start_tick) >=
					USB_TOUCH_REPORT_STALE_PENDING_MS) {
				touch_hid_stats.stale_drop_count++;
#if TOUCH_TRACE_ENABLE
				if (trace_held_touch != 0u) {
					touch_trace_usb.mode1_stale_after_trace++;
				}
#endif
				usb_reporter_touch_drop_pending();
			}
			return;
		}
	}

	if (elapsed < USB_TOUCH_REPORT_INTERVAL_MS) {
#if TOUCH_TRACE_ENABLE
		if (mode1_sent == 0u) {
			touch_trace_slot_ok = usb_reporter_touch_trace_slot_open(elapsed, now);
		}
#endif
		return;
	}
	if (input_snapshot_get_latest(&touch_ep.active_snapshot) == 0u) {
		return;
	}

	if (touch_ep.last_frame_start_tick != 0u) {
		uint32_t interval = now - touch_ep.last_frame_start_tick;
		touch_hid_stats.last_frame_interval_ms = interval;
		if (interval > touch_hid_stats.max_frame_interval_ms) {
			touch_hid_stats.max_frame_interval_ms = interval;
		}
	}
	touch_hid_stats.frame_start_count++;
	touch_ep.last_frame_start_tick = now;
	touch_ep.last_frame_start_slot = pass.slot;
	touch_ep.pending_frame_start_tick = now;
	touch_ep.part_index = 0u;
	touch_ep.frame_pending = 1u;
	(void)usb_reporter_touch_try_send_part();
}

uint8_t usb_reporter_init(void)
{
	if (cdc_high_queue == NULL) {
		cdc_high_queue = xQueueCreate(USB_REPORTER_CDC_HIGH_QUEUE_LENGTH,
				sizeof(usb_reporter_cdc_packet_t));
	}
	if (cdc_low_queue == NULL) {
		cdc_low_queue = xQueueCreate(USB_REPORTER_CDC_LOW_QUEUE_LENGTH,
				sizeof(usb_reporter_cdc_packet_t));
	}
	if (custom_hid_queue == NULL) {
		custom_hid_queue = xQueueCreate(USB_REPORTER_CUSTOM_QUEUE_LENGTH,
				sizeof(usb_reporter_custom_packet_t));
	}
	if (vendor_hid_queue == NULL) {
		vendor_hid_queue = xQueueCreate(USB_REPORTER_VENDOR_QUEUE_LENGTH,
				sizeof(usb_reporter_vendor_packet_t));
	}

	return (uint8_t)((cdc_high_queue != NULL) &&
			(cdc_low_queue != NULL) &&
			(custom_hid_queue != NULL) &&
			(vendor_hid_queue != NULL));
}

void usb_reporter_reset(void)
{
	memset(&cdc_stats, 0, sizeof(cdc_stats));
	memset(&touch_hid_stats, 0, sizeof(touch_hid_stats));
	memset(&watchdog_stats, 0, sizeof(watchdog_stats));
	memset(&cdc_ep, 0, sizeof(cdc_ep));
	memset(&cdc_live_latest, 0, sizeof(cdc_live_latest));
	cdc_live_latest_pending = 0u;
	memset(&custom_ep, 0, sizeof(custom_ep));
	memset(&vendor_ep, 0, sizeof(vendor_ep));
	memset(&touch_ep, 0, sizeof(touch_ep));
	memset(&pass, 0, sizeof(pass));
	memset(last_keyboard_report, 0, sizeof(last_keyboard_report));
	last_keyboard_report_valid = 0u;
	cdc_in_ready = 1u;
	cdc_in_watchdog_armed = 0u;
	cdc_in_flight_start_tick = 0u;
	cdc_in_flight_high = 0u;
	cdc_reader_seen = 0u;
	cdc_reader_last_tick = 0u;
	cdc_live_last_enqueue_tick = 0u;
	usb_in_gate_set_idle(&custom_hid_gate);
	usb_in_gate_set_idle(&vendor_hid_gate);
	usb_in_gate_set_idle(&keyboard_hid_gate);
	usb_in_gate_set_idle(&touch_hid_gate);
	usb_bus_reset_pending = 0u;
#if TOUCH_TRACE_ENABLE
	touch_inflight_is_trace = 0u;
	touch_trace_slot_ok = 0u;
	memset(&touch_trace_usb, 0, sizeof(touch_trace_usb));
#endif
	if (cdc_high_queue != NULL) {
		(void)xQueueReset(cdc_high_queue);
	}
	if (cdc_low_queue != NULL) {
		(void)xQueueReset(cdc_low_queue);
	}
	if (custom_hid_queue != NULL) {
		(void)xQueueReset(custom_hid_queue);
	}
	if (vendor_hid_queue != NULL) {
		(void)xQueueReset(vendor_hid_queue);
	}
}

uint8_t usb_reporter_pass_begin(uint8_t synced, uint32_t frame,
		uint8_t position)
{
	uint8_t move = 0u;

	pass.next_synced = synced;
	pass.next_frame = frame;
	pass.position = position;
	pass.given = 1u;
	if ((synced == 0u) || (pass.synced == 0u) || (frame != (pass.frame + 1u))) {
		return 0u;
	}
	/* Consecutive SOF-placed passes: what the last one submitted should have
	 * been collected in between. */
	if (pass.touch_submitted != 0u) {
		pass.window_checked++;
		if (touch_hid_gate.ready == 0u) {
			pass.window_missed++;
			pass.missed_total++;
		}
	}
	if (pass.custom_submitted != 0u) {
		pass.window_checked++;
		if (custom_hid_gate.ready == 0u) {
			pass.window_missed++;
			pass.missed_total++;
		}
	}
	pass.window_passes++;
	if (pass.window_passes >= USB_REPORTER_PASS_WINDOW) {
		move = (uint8_t)((pass.window_checked >= USB_REPORTER_PASS_MIN_CHECKED) &&
				((uint32_t)pass.window_missed * 4u > pass.window_checked));
		pass.window_passes = 0u;
		pass.window_checked = 0u;
		pass.window_missed = 0u;
	}
	return move;
}

/* Advance the pass clock (see usb_reporter_pass_t). */
static void usb_reporter_pass_clock(uint32_t now)
{
	uint8_t synced = (uint8_t)((pass.given != 0u) && (pass.next_synced != 0u));

	if ((synced != 0u) && (pass.synced != 0u)) {
		pass.slot += pass.next_frame - pass.frame;
	} else {
		pass.slot += now - pass.tick;
	}
	pass.synced = synced;
	pass.frame = pass.next_frame;
	pass.tick = now;
	pass.given = 0u;
	pass.touch_submitted = 0u;
	pass.custom_submitted = 0u;
}

void usb_reporter_service(uint8_t debug_flag, uint8_t debug_stream_mode,
		uint8_t heartbeat_active, uint8_t cdc_heartbeat_active,
		uint8_t touch_scan_enabled, uint8_t benchmark_quiet)
{
	uint8_t bus_reset;
#if TOUCH_TRACE_ENABLE
	uint8_t debug = (uint8_t)(debug_flag != 0u);
	uint8_t game_path = (uint8_t)(
			(debug * TOUCH_TRACE_PATH_DEBUG) |
			((debug & (uint8_t)(debug_stream_mode == SERIAL_DEBUG_STREAM_MODE_RAW_34)) *
					TOUCH_TRACE_PATH_RAW_34) |
			((uint8_t)(heartbeat_active != 0u) * TOUCH_TRACE_PATH_HEARTBEAT) |
			((uint8_t)(touch_scan_enabled != 0u) * TOUCH_TRACE_PATH_TOUCH_SCAN) |
			((uint8_t)(benchmark_quiet != 0u) * TOUCH_TRACE_PATH_BENCHMARK_QUIET) |
			((uint8_t)(cdc_heartbeat_active != 0u) * TOUCH_TRACE_PATH_CDC_HEARTBEAT));
	/* Before the slot decision: a change makes a STATUS due. */
	touch_trace_note_game_path(game_path);
#endif

	usb_reporter_pass_clock(HAL_GetTick());
	/* Only for its expiry latch: see usb_reporter_cdc_reader_active(). */
	(void)usb_reporter_cdc_reader_active();

	taskENTER_CRITICAL();
	bus_reset = usb_bus_reset_pending;
	usb_bus_reset_pending = 0u;
	taskEXIT_CRITICAL();
	if (bus_reset != 0u) {
		uint8_t touch_was_in_flight = (uint8_t)(touch_hid_gate.ready == 0u);

		cdc_in_ready = 1u;
		cdc_in_watchdog_armed = 0u;
		cdc_in_flight_start_tick = 0u;
		usb_in_gate_set_idle(&custom_hid_gate);
		usb_in_gate_set_idle(&vendor_hid_gate);
		usb_in_gate_set_idle(&keyboard_hid_gate);
		usb_in_gate_set_idle(&touch_hid_gate);
		last_keyboard_report_valid = 0u;
#if TOUCH_TRACE_ENABLE
		/* The trace report the reset took is counted as a trace loss, never as
		 * a dropped mode-1 frame; a pending mode-1 frame is lost as before. */
		if ((touch_was_in_flight != 0u) && (touch_inflight_is_trace != 0u)) {
			touch_trace_usb.trace_abort_total++;
			touch_was_in_flight = 0u;
		}
		touch_inflight_is_trace = 0u;
#endif
		if (touch_ep.frame_pending != 0u) {
			usb_reporter_touch_drop_pending();
		} else if (touch_was_in_flight != 0u) {
			touch_ep.dropped_frames++;
			touch_hid_stats.dropped_frames = touch_ep.dropped_frames;
		}
	}

	usb_reporter_maybe_enqueue_cdc_live(debug_flag, debug_stream_mode,
			cdc_heartbeat_active, touch_scan_enabled, benchmark_quiet);
	usb_reporter_maybe_enqueue_custom_buttons(debug_flag, debug_stream_mode);
	usb_reporter_keyboard_service(heartbeat_active);
	usb_reporter_touch_service();
	usb_reporter_custom_service_endpoint();
	usb_reporter_vendor_service_endpoint();
	usb_reporter_cdc_service_endpoint();
#if TOUCH_TRACE_ENABLE
	if (touch_trace_slot_ok != 0u) {
		usb_reporter_touch_trace_submit(game_path);
	}
#endif
}

uint8_t usb_reporter_cdc_enqueue_high(const uint8_t *buf, uint16_t len)
{
	return usb_reporter_cdc_enqueue(cdc_high_queue, buf, len);
}

uint8_t usb_reporter_cdc_enqueue_high_isr(const uint8_t *buf, uint16_t len)
{
	usb_reporter_cdc_packet_t packet;
	BaseType_t higher_priority_task_woken = pdFALSE;

	if ((cdc_high_queue == NULL) || (buf == NULL) || (len == 0u) ||
			(len > sizeof(packet.data))) {
		return 0u;
	}

	packet.len = len;
	packet.enqueue_tick = HAL_GetTick();
	memcpy(packet.data, buf, len);

	if (xQueueSendFromISR(cdc_high_queue, &packet,
			&higher_priority_task_woken) != pdPASS) {
		cdc_stats.high_drop_count++;
		return 0u;
	}

	cdc_stats.high_enqueued_count++;
	portYIELD_FROM_ISR(higher_priority_task_woken);
	return 1u;
}

uint8_t usb_reporter_cdc_enqueue_low(const uint8_t *buf, uint16_t len)
{
	return usb_reporter_cdc_enqueue(cdc_low_queue, buf, len);
}

uint32_t usb_reporter_cdc_low_spaces_available(void)
{
	return (cdc_low_queue != NULL) ?
			(uint32_t)uxQueueSpacesAvailable(cdc_low_queue) : 0u;
}

void usb_reporter_cdc_stats_reset(void)
{
	memset(&cdc_stats, 0, sizeof(cdc_stats));
	watchdog_stats.cdc_abort_count = 0u;
}

void usb_reporter_cdc_stats_snapshot(usb_cdc_tx_stats_t *stats_out,
		uint32_t *high_depth_out, uint32_t *low_depth_out)
{
	if (stats_out != NULL) {
		*stats_out = cdc_stats;
	}
	if (high_depth_out != NULL) {
		*high_depth_out = (cdc_high_queue != NULL) ?
				(uint32_t)uxQueueMessagesWaiting(cdc_high_queue) : 0u;
	}
	if (low_depth_out != NULL) {
		*low_depth_out = (cdc_low_queue != NULL) ?
				(uint32_t)uxQueueMessagesWaiting(cdc_low_queue) : 0u;
		if (cdc_live_latest_pending != 0u) {
			(*low_depth_out)++;
		}
	}
}

void usb_reporter_touch_hid_stats_reset(void)
{
	memset(&touch_hid_stats, 0, sizeof(touch_hid_stats));
	touch_ep.dropped_frames = 0u;
	watchdog_stats.touch_abort_count = 0u;
}

void usb_reporter_touch_hid_stats_snapshot(usb_touch_hid_stats_t *stats_out)
{
	if (stats_out != NULL) {
		*stats_out = touch_hid_stats;
		stats_out->dropped_frames = touch_ep.dropped_frames;
		stats_out->pending = touch_ep.frame_pending;
		stats_out->part_index = touch_ep.part_index;
		stats_out->in_ready = touch_hid_gate.ready;
	}
}

void usb_reporter_watchdog_stats_get(usb_reporter_watchdog_stats_t *out)
{
	/* Each counter is one aligned word incremented by the UsbTx task only, so
	 * a plain copy from any task is safe; the fields may just be a pass apart. */
	if (out != NULL) {
		*out = watchdog_stats;
	}
}

uint8_t usb_reporter_custom_hid_enqueue(const uint8_t *report, uint16_t len)
{
	usb_reporter_custom_packet_t packet;

	if ((custom_hid_queue == NULL) || (report == NULL) ||
			(len == 0u) || (len > sizeof(packet.data))) {
		return 0u;
	}

	packet.len = len;
	memset(packet.data, 0, sizeof(packet.data));
	memcpy(packet.data, report, len);
	return (uint8_t)(xQueueSend(custom_hid_queue, &packet, 0) == pdPASS);
}

uint8_t usb_reporter_vendor_hid_enqueue(const uint8_t *report, uint16_t len)
{
	usb_reporter_vendor_packet_t packet;

	if ((vendor_hid_queue == NULL) || (report == NULL) ||
			(len == 0u) || (len > sizeof(packet.data))) {
		return 0u;
	}

	packet.len = sizeof(packet.data);
	memset(packet.data, 0, sizeof(packet.data));
	memcpy(packet.data, report, len);
	return (uint8_t)(xQueueSend(vendor_hid_queue, &packet, 0) == pdPASS);
}

void usb_reporter_notify_cdc_in_complete(uint8_t cdc_ch)
{
	if (cdc_ch == 0u) {
		cdc_in_ready = 1u;
		cdc_in_watchdog_armed = 0u;
		cdc_in_flight_start_tick = 0u;
		cdc_reader_last_tick = HAL_GetTick();
		cdc_reader_seen = 1u;
	}
}

/* A CDC IN completion within the window: a program holds the COM port open and
 * reads it. The hardware cannot tell more (DTR is not reliable: the game's .NET
 * SerialPort does not raise it). Latched like the heartbeat hold: the elapsed
 * time is unsigned, so a completion 2^32 ms old would look fresh again, and
 * UsbTx_Task calls this every pass to clear the latch long before that. */
uint8_t usb_reporter_cdc_reader_active(void)
{
	uint8_t active = 0u;
	uint32_t primask = critical_section_enter();

	if (cdc_reader_seen != 0u) {
		if ((uint32_t)(HAL_GetTick() - cdc_reader_last_tick) <
				USB_REPORTER_CDC_READER_WINDOW_MS) {
			active = 1u;
		} else {
			cdc_reader_seen = 0u;
		}
	}
	critical_section_exit(primask);

	return active;
}

/* Whether a reply queued on `transport` is still on its way: in the queue, held
 * in the endpoint slot, or submitted and not yet completed. Vendor HID IN
 * carries nothing but replies; on CDC only the high queue counts (the replies,
 * the legacy echoes and the benchmark event), not the live stream or the debug
 * stream. A reply the in-flight watchdog or the CDC give-up dropped counts as
 * gone. It may not be: the G4 endpoint flush is empty, so the packet stays
 * armed and a host that polls late still reads it, unless the next submit on
 * that endpoint rewrites it first. Callers bound their wait regardless.
 * Command_Task only. It is the one producer of replies, and UsbTx_Task, which
 * owns the endpoint state, preempts it, so a service pass is never seen half
 * done (between a dequeue and its pending flag). */
uint8_t usb_reporter_reply_pending(uint8_t transport)
{
	if (transport == SERIAL_COMMAND_TRANSPORT_CDC) {
		return (uint8_t)((usb_reporter_cdc_high_waiting() != 0u) ||
				((cdc_ep.pending != 0u) && (cdc_ep.high_packet != 0u)) ||
				((cdc_in_ready == 0u) && (cdc_in_flight_high != 0u)));
	}
	return (uint8_t)(((vendor_hid_queue != NULL) &&
			(uxQueueMessagesWaiting(vendor_hid_queue) != 0u)) ||
			(vendor_ep.pending != 0u) || (vendor_hid_gate.ready == 0u));
}

void usb_reporter_notify_custom_hid_in_complete(void)
{
	usb_in_gate_set_idle(&custom_hid_gate);
}

void usb_reporter_notify_vendor_hid_in_complete(void)
{
	usb_in_gate_set_idle(&vendor_hid_gate);
}

void usb_reporter_notify_keyboard_hid_in_complete(void)
{
	usb_in_gate_set_idle(&keyboard_hid_gate);
}

void usb_reporter_notify_touch_hid_in_complete(void)
{
	usb_in_gate_set_idle(&touch_hid_gate);
}

void usb_reporter_notify_bus_reset_from_isr(void)
{
	usb_bus_reset_pending = 1u;
}

void serial_reply_transport_set(uint8_t transport)
{
	reply_transport = transport;
}

uint8_t serial_cdc_tx_enqueue_high(const uint8_t *buf, uint16_t len)
{
	/* A command reply goes back the way its command came in. Every host that
	 * writes commands to the COM port reads the replies there (boot_test.py
	 * --app-jump, the AffineLab C IO DLL's board-info request, the old C
	 * config tool, touch_hid_monitor.py --cdc) and lost them while all replies
	 * went to vendor HID IN; no host sends on the port and reads vendor HID.
	 * Each CDC packet is one whole frame, so a reply never splits a live frame.
	 * The legacy ASCII echoes do not come through here: they always go to the
	 * COM port (usb_reporter_cdc_enqueue_high). */
	if (reply_transport == SERIAL_COMMAND_TRANSPORT_CDC) {
		return usb_reporter_cdc_enqueue_high(buf, len);
	}
	return usb_reporter_vendor_hid_enqueue(buf, len);
}

uint8_t serial_cdc_tx_enqueue_low(const uint8_t *buf, uint16_t len)
{
	return usb_reporter_cdc_enqueue_low(buf, len);
}

uint32_t serial_cdc_tx_low_spaces_available(void)
{
	return usb_reporter_cdc_low_spaces_available();
}

void usb_cdc_tx_stats_reset(void)
{
	usb_reporter_cdc_stats_reset();
}

void usb_cdc_tx_stats_snapshot(usb_cdc_tx_stats_t *stats_out, uint32_t *high_depth_out, uint32_t *low_depth_out)
{
	usb_reporter_cdc_stats_snapshot(stats_out, high_depth_out, low_depth_out);
}
