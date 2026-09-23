/* Host-native fixture for the USB IN in-flight watchdogs of usb_reporter.c.
 * The real reporter is spliced in below and driven through its public API
 * against a fake USB device; no target hardware is involved.
 *
 * Fake device: an IN endpoint is "busy" from an accepted submit until its
 * DataIn completion. The test fires completions by calling the reporter's real
 * completion handlers - between service passes, from inside the send (a DataIn
 * that beats the send function's return), from critical_section_exit(), which
 * is the first instant a masked USB interrupt can run on the target, or right
 * after the class reported an endpoint BUSY (fake_ready()). */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); return 1; } } while (0)

/* ---- FreeRTOS fakes ---------------------------------------------------- */
typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef uint32_t TickType_t;
#define pdFALSE 0
#define pdTRUE 1
#define pdPASS 1
#define pdFAIL 0
#define portYIELD_FROM_ISR(x) ((void)(x))
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)

typedef struct {
	size_t length, item_size, count, head;
	uint8_t *items;
} fake_queue_t;
typedef fake_queue_t *QueueHandle_t;

static QueueHandle_t xQueueCreate(size_t length, size_t item_size)
{
	fake_queue_t *q = calloc(1, sizeof(*q));

	if (q != NULL) {
		q->items = calloc(length, item_size);
		q->length = length;
		q->item_size = item_size;
	}
	return ((q != NULL) && (q->items != NULL)) ? q : NULL;
}

static BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t wait)
{
	(void)wait;
	if (q->count == q->length) {
		return pdFAIL;
	}
	memcpy(&q->items[((q->head + q->count) % q->length) * q->item_size], item, q->item_size);
	q->count++;
	return pdPASS;
}

static BaseType_t xQueueSendFromISR(QueueHandle_t q, const void *item, BaseType_t *woken)
{
	(void)woken;
	return xQueueSend(q, item, 0);
}

static BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t wait)
{
	(void)wait;
	if (q->count == 0u) {
		return pdFAIL;
	}
	memcpy(item, &q->items[q->head * q->item_size], q->item_size);
	q->head = (q->head + 1u) % q->length;
	q->count--;
	return pdPASS;
}

static BaseType_t xQueueReset(QueueHandle_t q) { q->count = 0u; q->head = 0u; return pdPASS; }
static UBaseType_t uxQueueMessagesWaiting(QueueHandle_t q) { return (UBaseType_t)q->count; }
static UBaseType_t uxQueueSpacesAvailable(QueueHandle_t q) { return (UBaseType_t)(q->length - q->count); }

/* ---- USB device fake --------------------------------------------------- */
#define USBD_OK 0u
#define USBD_BUSY 1u
#define USBD_FAIL 3u
#define USBD_STATE_CONFIGURED 3u
#define TOUCH_HID_REPORT_ID 0x31u
#define SERIAL_CMD_AUTO_SCAN 0x01u
#define SERIAL_DEBUG_STREAM_MODE_RAW_34 1u
#define SERIAL_COMMAND_TRANSPORT_CDC 0u
#define SERIAL_COMMAND_TRANSPORT_VENDOR_HID 1u
/* The CDC live stream is not under test; its frame builders produce nothing. */
#define serial_reports_build_live_state_frame(cmd, snap, buf, len) (0u)
#define serial_reports_build_touch_scan_frame(snap, buf, len) (0u)

typedef struct { uint8_t dev_state; } USBD_HandleTypeDef;
USBD_HandleTypeDef hUsbDevice;
/* Key map input of firmware up to v1.6.2-beta.3; later firmware has its own
 * per-role table and asks for the role that picked the USB PID. */
uint8_t keyboard_sheet[14];
static uint8_t USBD_GetControllerRole(void) { return 1u; }

enum { EP_CDC, EP_CUSTOM, EP_VENDOR, EP_KEYBOARD, EP_TOUCH, EP_COUNT };

static struct {
	int busy;		/* a transfer is in flight (class state BUSY) */
	int sends;		/* accepted submits */
	int abort_calls;	/* abort attempts that reached the class layer */
	int aborts;		/* aborts that flushed the endpoint */
	int aborts_idle;	/* ...of those, the transfer had already completed */
	uint8_t send_result;	/* forced submit result, USBD_OK = accept */
	int fast_complete;	/* DataIn fires before the send function returns */
} ep[EP_COUNT];

static uint32_t tick;
static int guard_held;		/* another task owns the shared USB TX guard */
static int guard_owned;		/* the reporter owns it right now */
static int fake_faults;		/* broken invariants, see fake_usb_call() */
static int cs_depth, cs_exits;
static int cs_inject_at;	/* complete at this critical-section exit (1-based), 0 = never */
static int cs_inject_ep;	/* endpoint to complete, EP_COUNT = all of them */
static int cs_injected;
static int ready_inject_ep;	/* complete this endpoint right after it was read as BUSY, -1 = never */
static int ready_injected;

void usb_reporter_notify_cdc_in_complete(uint8_t cdc_ch);
void usb_reporter_notify_custom_hid_in_complete(void);
void usb_reporter_notify_vendor_hid_in_complete(void);
void usb_reporter_notify_keyboard_hid_in_complete(void);
void usb_reporter_notify_touch_hid_in_complete(void);

/* Hardware only completes what is in flight. */
static void fake_complete(int e)
{
	if (ep[e].busy == 0) {
		return;
	}
	ep[e].busy = 0;
	switch (e) {
	case EP_CDC: usb_reporter_notify_cdc_in_complete(0u); break;
	case EP_CUSTOM: usb_reporter_notify_custom_hid_in_complete(); break;
	case EP_VENDOR: usb_reporter_notify_vendor_hid_in_complete(); break;
	case EP_KEYBOARD: usb_reporter_notify_keyboard_hid_in_complete(); break;
	default: usb_reporter_notify_touch_hid_in_complete(); break;
	}
}

static void fake_complete_all(void)
{
	for (int e = 0; e < EP_COUNT; e++) {
		fake_complete(e);
	}
}

static uint32_t critical_section_enter(void)
{
	if (cs_depth++ != 0) {
		fake_faults++;
	}
	return 0u;
}

static void critical_section_exit(uint32_t primask)
{
	(void)primask;
	cs_depth--;
	cs_exits++;
	if (cs_exits == cs_inject_at) {
		cs_injected++;
		if (cs_inject_ep == EP_COUNT) {
			fake_complete_all();
		} else {
			fake_complete(cs_inject_ep);
		}
	}
}

/* The USB stack must never be entered with interrupts masked (that would turn
 * the short snapshot into a long, possibly blocking critical section). */
static void fake_usb_call(void)
{
	if (cs_depth != 0) {
		fake_faults++;
	}
}

static uint8_t fake_ready(int e)
{
	uint8_t ready;

	fake_usb_call();
	ready = (uint8_t)((hUsbDevice.dev_state == USBD_STATE_CONFIGURED) && (ep[e].busy == 0));
	/* One-shot: the DataIn lands right after the class state was read as BUSY,
	 * so the caller goes on with an answer that is already out of date. */
	if ((e == ready_inject_ep) && (ready == 0u)) {
		ready_inject_ep = -1;
		ready_injected++;
		fake_complete(e);
	}
	return ready;
}

static uint8_t fake_send(int e, int takes_guard)
{
	fake_usb_call();
	if ((takes_guard != 0) && (guard_held != 0)) {
		return USBD_BUSY;
	}
	if ((takes_guard == 0) && (guard_owned == 0)) {
		fake_faults++;
	}
	if ((hUsbDevice.dev_state != USBD_STATE_CONFIGURED) || (ep[e].busy != 0)) {
		return USBD_BUSY;
	}
	if (ep[e].send_result != USBD_OK) {
		return ep[e].send_result;
	}
	ep[e].busy = 1;
	ep[e].sends++;
	if (ep[e].fast_complete != 0) {
		fake_complete(e);
	}
	return USBD_OK;
}

static uint8_t fake_abort(int e, int takes_guard)
{
	fake_usb_call();
	ep[e].abort_calls++;
	if ((takes_guard != 0) && (guard_held != 0)) {
		return USBD_BUSY;
	}
	if ((takes_guard == 0) && (guard_owned == 0)) {
		fake_faults++;
	}
	if (ep[e].busy == 0) {
		ep[e].aborts_idle++;
	}
	ep[e].busy = 0;
	ep[e].aborts++;
	return USBD_OK;
}

static uint32_t HAL_GetTick(void) { return tick; }
static uint8_t capsense_sim_is_enabled(void) { return 0u; }

static uint8_t UsbTxGuard_Take(uint32_t timeout_ms)
{
	(void)timeout_ms;
	fake_usb_call();
	if (guard_held != 0) {
		return 0u;
	}
	if (guard_owned++ != 0) {
		fake_faults++;
	}
	return 1u;
}

static void UsbTxGuard_Give(void)
{
	if (--guard_owned != 0) {
		fake_faults++;
	}
}

static uint8_t CDC_TransmitReady(uint8_t ch) { (void)ch; return fake_ready(EP_CDC); }
static uint8_t CDC_Transmit(uint8_t ch, uint8_t *b, uint16_t n) { (void)ch; (void)b; (void)n; return fake_send(EP_CDC, 1); }
static uint8_t CDC_AbortTx(uint8_t ch) { (void)ch; return fake_abort(EP_CDC, 1); }
static uint8_t mai2_hid_custom_ready(void) { return fake_ready(EP_CUSTOM); }
static uint8_t mai2_hid_custom_send_report(uint8_t *b, uint16_t n) { (void)b; (void)n; return fake_send(EP_CUSTOM, 1); }
static uint8_t mai2_hid_custom_abort(void) { return fake_abort(EP_CUSTOM, 1); }
static uint8_t mai2_hid_vendor_ready(void) { return fake_ready(EP_VENDOR); }
static uint8_t mai2_hid_vendor_send_report(uint8_t *b, uint16_t n) { (void)b; (void)n; return fake_send(EP_VENDOR, 1); }
static uint8_t mai2_hid_vendor_abort(void) { return fake_abort(EP_VENDOR, 1); }
static uint8_t mai2_hid_touch_ready(void) { return fake_ready(EP_TOUCH); }
static uint8_t mai2_hid_touch_send_report(uint8_t *b, uint16_t n) { (void)b; (void)n; return fake_send(EP_TOUCH, 1); }
static uint8_t mai2_hid_touch_abort(void) { return fake_abort(EP_TOUCH, 1); }
/* The keyboard class is called with the guard already taken by the reporter. */
static uint8_t USBD_HID_Keyboard_IsReady(USBD_HandleTypeDef *d) { (void)d; return fake_ready(EP_KEYBOARD); }
static uint8_t USBD_HID_Keybaord_SendReport(USBD_HandleTypeDef *d, uint8_t *b, uint16_t n) { (void)d; (void)b; (void)n; return fake_send(EP_KEYBOARD, 0); }
static uint8_t USBD_HID_Keyboard_AbortIn(USBD_HandleTypeDef *d) { (void)d; return fake_abort(EP_KEYBOARD, 0); }

/* FIRMWARE_MODULE */

/* ---- test world -------------------------------------------------------- */
/* The cases drive all five endpoints with one shared deadline. */
#define GIVEUP_MS USB_REPORTER_HID_RETRY_GIVEUP_MS
_Static_assert(USB_REPORTER_CDC_RETRY_GIVEUP_MS == USB_REPORTER_HID_RETRY_GIVEUP_MS,
		"CDC and HID in-flight timeouts differ: split GIVEUP_MS per endpoint");

static input_snapshot_t fake_snapshot;

uint8_t input_snapshot_get_latest(input_snapshot_t *snapshot_out)
{
	*snapshot_out = fake_snapshot;
	return 1u;
}

static void world_reset(uint32_t t0)
{
	memset(ep, 0, sizeof(ep));
	memset(&fake_snapshot, 0, sizeof(fake_snapshot));
	for (int i = 0; i < 14; i++) {
		keyboard_sheet[i] = (uint8_t)(4 + i);
	}
	guard_held = guard_owned = fake_faults = 0;
	cs_depth = cs_exits = cs_inject_at = cs_injected = 0;
	ready_inject_ep = -1;
	ready_injected = 0;
	hUsbDevice.dev_state = USBD_STATE_CONFIGURED;
	tick = t0;
	(void)usb_reporter_init();
	usb_reporter_reset();
}

static void service(void)
{
#ifdef USB_TEST_HAVE_CDC_HEARTBEAT_ARG
	usb_reporter_service(0u, 0u, 0u, 0u, 0u, 0u);
#else
	usb_reporter_service(0u, 0u, 0u, 0u, 0u);
#endif
}

/* Complete everything, advance 1 ms, service - n times. */
static void settle(int n)
{
	while (n-- > 0) {
		fake_complete_all();
		tick++;
		service();
	}
	fake_complete_all();
}

static void inject_completion(int e, int exit_index)
{
	cs_exits = 0;
	cs_injected = 0;
	cs_inject_ep = e;
	cs_inject_at = exit_index;
}

/* One service pass that puts a transfer in flight on all five endpoints at the
 * current tick. A second vendor/CDC packet stays queued: the CDC watchdog is
 * only evaluated while CDC has something to send. */
static int submit_all(void)
{
	static const uint8_t payload[4] = {1u, 2u, 3u, 4u};
	int before[EP_COUNT];

	for (int e = 0; e < EP_COUNT; e++) {
		before[e] = ep[e].sends;
	}
	fake_snapshot.button_bits[0] ^= 1u;	/* a changed keyboard report must go out */
	for (int i = 0; i < 2; i++) {
		CHECK(usb_reporter_vendor_hid_enqueue(payload, sizeof(payload)) != 0u);
		CHECK(usb_reporter_cdc_enqueue_low(payload, sizeof(payload)) != 0u);
	}
	service();
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK((ep[e].sends == before[e] + 1) && (ep[e].busy != 0));
	}
	return 0;
}

static int watchdog_counts(uint32_t cdc, uint32_t hid, uint32_t touch)
{
#ifdef USB_TEST_HAVE_WATCHDOG_STATS
	usb_reporter_watchdog_stats_t s;

	memset(&s, 0xFF, sizeof(s));
	usb_reporter_watchdog_stats_get(NULL);
	usb_reporter_watchdog_stats_get(&s);
	return (s.cdc_abort_count == cdc) && (s.custom_abort_count == hid) &&
			(s.vendor_abort_count == hid) && (s.keyboard_abort_count == hid) &&
			(s.touch_abort_count == touch);
#else
	/* Revision without the counters (FW_TEST_REV): the behavioural checks still
	 * run; the Python test asserts separately that the API exists. */
	(void)cdc; (void)hid; (void)touch;
	return 1;
#endif
}

static int invariants_ok(void)
{
	return (fake_faults == 0) && (guard_owned == 0) && (cs_depth == 0);
}

/* No watchdog recovery of any kind, attempted or counted. */
static int no_recovery(void)
{
	usb_cdc_tx_stats_t cdc;

	usb_reporter_cdc_stats_snapshot(&cdc, NULL, NULL);
	for (int e = 0; e < EP_COUNT; e++) {
		if (ep[e].abort_calls != 0) {
			return 0;
		}
	}
	return (cdc.tx_giveup_count == 0u) && watchdog_counts(0u, 0u, 0u) && invariants_ok();
}

/* ...and no delayed or dropped transfer either. */
static int quiet(void)
{
	usb_cdc_tx_stats_t cdc;
	usb_touch_hid_stats_t touch;

	usb_reporter_cdc_stats_snapshot(&cdc, NULL, NULL);
	usb_reporter_touch_hid_stats_snapshot(&touch);
	return no_recovery() && (cdc.max_tx_latency_ms < GIVEUP_MS) &&
			(touch.dropped_frames == 0u) && (touch.send_fail_count == 0u);
}

/* (e) truth table of the pure expiry helper */
static int case_helper_truth_table(void)
{
#ifdef USB_TEST_HAVE_EXPIRED_HELPER
	CHECK(usb_in_flight_expired(1u, 1u, 0u, 100000u, 50u) == 0u);	/* completed */
	CHECK(usb_in_flight_expired(1u, 0u, 0u, 100000u, 50u) == 0u);	/* idle */
	CHECK(usb_in_flight_expired(0u, 0u, 0u, 100000u, 50u) == 0u);	/* not armed: tick 0 is no deadline */
	CHECK(usb_in_flight_expired(0u, 1u, 1000u, 1000u, 50u) == 0u);
	CHECK(usb_in_flight_expired(0u, 1u, 1000u, 1049u, 50u) == 0u);
	CHECK(usb_in_flight_expired(0u, 1u, 1000u, 1050u, 50u) == 1u);
	CHECK(usb_in_flight_expired(0u, 1u, 1000u, 99999u, 50u) == 1u);
	CHECK(usb_in_flight_expired(0u, 1u, 0u, 49u, 50u) == 0u);	/* armed at tick 0 */
	CHECK(usb_in_flight_expired(0u, 1u, 0u, 50u, 50u) == 1u);
	CHECK(usb_in_flight_expired(0u, 1u, 0xFFFFFFF0u, 0x00000021u, 50u) == 0u);	/* 49 ms across the wrap */
	CHECK(usb_in_flight_expired(0u, 1u, 0xFFFFFFF0u, 0x00000022u, 50u) == 1u);	/* 50 ms across the wrap */
	CHECK(usb_in_flight_expired(0u, 1u, 0xFFFFFFFFu, 0x00000031u, 50u) == 1u);
	CHECK(usb_in_flight_expired(0u, 1u, 0xFFFFFFFFu, 0xFFFFFFFFu, 50u) == 0u);
	return 0;
#else
	fprintf(stderr, "usb_in_flight_expired() is missing\n");
	return 1;
#endif
}

/* (a) A completion lands right after the gate snapshot of a FRESH transfer.
 * Swept over every critical-section exit of the pass, so it holds wherever
 * the snapshots sit. */
static int case_fresh_completion_after_snapshot(void)
{
	/* Far from 0 on purpose: the completion handler zeroes the start tick, and
	 * any decision taken against that zero would look expired. */
	const uint32_t t0 = 100000u;
	int exits;

	world_reset(t0);
	CHECK(submit_all() == 0);
	tick = t0 + 3u;
	inject_completion(0, 0);
	service();
	exits = cs_exits;
	/* Every endpoint is in flight here, so every gate must have been copied
	 * under mask. Without critical sections there is nowhere to inject. */
	CHECK(exits >= EP_COUNT);

	for (int e = 0; e <= EP_COUNT; e++) {
		for (int k = 1; k <= exits; k++) {
			world_reset(t0);
			CHECK(submit_all() == 0);
			tick = t0 + 3u;
			inject_completion(e, k);
			service();
			CHECK(cs_injected == 1);
			CHECK(quiet());
			fake_snapshot.button_bits[0] ^= 1u;
			settle(12);
			CHECK(quiet());
			for (int x = 0; x < EP_COUNT; x++) {
				CHECK(ep[x].sends >= 2);	/* no gate was left wedged */
			}
		}
	}
	return 0;
}

/* (b) and (d, wrap): a genuinely stranded transfer is aborted exactly once. */
static int case_stranded_transfer(uint32_t t0)
{
	usb_cdc_tx_stats_t cdc;
	usb_touch_hid_stats_t touch;

	world_reset(t0);
	CHECK(submit_all() == 0);
	tick = t0 + GIVEUP_MS - 1u;
	service();
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK(ep[e].abort_calls == 0);
	}
	CHECK(watchdog_counts(0u, 0u, 0u));

	tick = t0 + GIVEUP_MS;
	service();
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK((ep[e].abort_calls == 1) && (ep[e].aborts == 1) && (ep[e].aborts_idle == 0));
	}
	CHECK(watchdog_counts(1u, 1u, 1u));

	/* Re-armed: traffic resumes, and one recovery was all it took. */
	fake_snapshot.button_bits[0] ^= 1u;
	settle(12);
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK((ep[e].abort_calls == 1) && (ep[e].sends >= 2));
	}
	CHECK(watchdog_counts(1u, 1u, 1u));

	/* Pre-existing stats semantics are untouched: one CDC give-up with the real
	 * 50 ms latency; one stale drop plus one watchdog drop on touch. */
	usb_reporter_cdc_stats_snapshot(&cdc, NULL, NULL);
	usb_reporter_touch_hid_stats_snapshot(&touch);
	CHECK((cdc.tx_giveup_count == 1u) && (cdc.max_tx_latency_ms == GIVEUP_MS));
	CHECK((touch.stale_drop_count == 1u) && (touch.dropped_frames == 2u));

#ifdef USB_TEST_HAVE_WATCHDOG_STATS
	usb_reporter_cdc_stats_reset();
	CHECK(watchdog_counts(0u, 1u, 1u));
	usb_reporter_touch_hid_stats_reset();
	CHECK(watchdog_counts(0u, 1u, 0u));
	usb_reporter_reset();
	CHECK(watchdog_counts(0u, 0u, 0u));
#endif
	CHECK(invariants_ok());
	return 0;
}

/* (c) the abort returns BUSY: stay armed, retry every pass, recover once. */
static int case_abort_busy_retries(void)
{
	const uint32_t t0 = 5000u;
	usb_cdc_tx_stats_t cdc;

	world_reset(t0);
	CHECK(submit_all() == 0);
	guard_held = 1;
	tick = t0 + GIVEUP_MS;
	service();
	tick++;
	service();
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK((ep[e].aborts == 0) && (ep[e].sends == 1) && (ep[e].busy != 0));
		/* The keyboard path takes the guard itself and so never reaches the class. */
		CHECK(ep[e].abort_calls == ((e == EP_KEYBOARD) ? 0 : 2));
	}
	CHECK(watchdog_counts(0u, 0u, 0u));
	usb_reporter_cdc_stats_snapshot(&cdc, NULL, NULL);
	CHECK(cdc.tx_giveup_count == 0u);

	guard_held = 0;
	tick++;
	service();
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK(ep[e].aborts == 1);
	}
	CHECK(watchdog_counts(1u, 1u, 1u));

	fake_snapshot.button_bits[0] ^= 1u;
	settle(12);
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK((ep[e].aborts == 1) && (ep[e].sends >= 2));
	}
	CHECK(watchdog_counts(1u, 1u, 1u));
	CHECK(invariants_ok());
	return 0;
}

/* (d, tick 0) all five transfers are submitted at HAL tick 0 exactly. */
static int case_submitted_at_tick_zero(void)
{
	int stranded_sends[EP_COUNT];

	/* Warm up just before the wrap so that the touch frame interval has
	 * elapsed at tick 0 and every gate is idle again. */
	world_reset(0xFFFFFFF6u);
	settle(1);
	tick = 0u;
	CHECK(submit_all() == 0);

	for (int e = 0; e < EP_COUNT; e++) {
		stranded_sends[e] = ep[e].sends;
	}

	tick = GIVEUP_MS - 1u;
	service();
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK(ep[e].abort_calls == 0);
	}
	tick = GIVEUP_MS;
	service();
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK((ep[e].abort_calls == 1) && (ep[e].aborts == 1));
	}
	CHECK(watchdog_counts(1u, 1u, 1u));

	fake_snapshot.button_bits[0] ^= 1u;
	settle(12);
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK((ep[e].abort_calls == 1) && (ep[e].sends > stranded_sends[e]));
	}
	CHECK(invariants_ok());
	return 0;
}

/* Residual race, accepted by design: the completion lands after the snapshot of
 * an EXPIRED transfer, before the abort. The abort may then hit an idle
 * endpoint, which must stay harmless. Swept over every exit like case (a); for
 * each endpoint at least one exit must produce exactly that interleaving, which
 * also proves its decision was taken from a masked snapshot. */
static int case_completion_races_expired_abort(void)
{
	const uint32_t t0 = 100000u;
	usb_cdc_tx_stats_t cdc;
	int exits;

	world_reset(t0);
	CHECK(submit_all() == 0);
	tick = t0 + GIVEUP_MS;
	inject_completion(0, 0);
	service();
	exits = cs_exits;
	CHECK(exits >= EP_COUNT);

	for (int e = 0; e < EP_COUNT; e++) {
		int raced = 0;

		for (int k = 1; k <= exits; k++) {
			world_reset(t0);
			CHECK(submit_all() == 0);
			tick = t0 + GIVEUP_MS;
			inject_completion(e, k);
			service();
			CHECK(cs_injected == 1);
			raced += ep[e].aborts_idle;
			fake_snapshot.button_bits[0] ^= 1u;
			settle(12);
			for (int x = 0; x < EP_COUNT; x++) {
				CHECK(ep[x].abort_calls == ((x == e) ? ep[e].aborts : 1));
				CHECK((ep[x].aborts <= 1) && (ep[x].sends >= 2));
			}
			/* The CDC latency stat comes from the snapshot, never from the
			 * tick the racing completion zeroed (that would read ~uptime). */
			usb_reporter_cdc_stats_snapshot(&cdc, NULL, NULL);
			CHECK(cdc.max_tx_latency_ms <= GIVEUP_MS + 12u);
			CHECK(invariants_ok());
		}
		CHECK(raced >= 1);
	}
	return 0;
}

/* The watchdog only ever fires for a transfer that is really in flight. */
static int case_idle_gates_never_abort(void)
{
	static const uint8_t payload[4] = {1u, 2u, 3u, 4u};
	const uint32_t t0 = 7000u;

	/* Rejected submits must cancel the pre-armed gate. */
	world_reset(t0);
	for (int e = 0; e < EP_COUNT; e++) {
		ep[e].send_result = USBD_BUSY;
	}
	for (int i = 0; i < 150; i++) {
		fake_snapshot.button_bits[0] ^= 1u;
		(void)usb_reporter_vendor_hid_enqueue(payload, sizeof(payload));
		(void)usb_reporter_cdc_enqueue_low(payload, sizeof(payload));
		tick++;
		service();
	}
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK((ep[e].sends == 0) && (ep[e].abort_calls == 0));
	}
	CHECK(watchdog_counts(0u, 0u, 0u));

	/* Bus reset with transfers stranded: the old deadline must not fire on the
	 * transfers submitted after the reset. */
	world_reset(t0);
	CHECK(submit_all() == 0);
	tick = t0 + 40u;
	for (int e = 0; e < EP_COUNT; e++) {
		ep[e].busy = 0;		/* the reset flushed the hardware endpoints */
	}
	usb_reporter_notify_bus_reset_from_isr();
	fake_snapshot.button_bits[0] ^= 1u;
	service();
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK((ep[e].sends == 2) && (ep[e].busy != 0));
	}
	/* CDC only evaluates its watchdog while it has something to send. */
	CHECK(usb_reporter_cdc_enqueue_low(payload, sizeof(payload)) != 0u);
	tick = t0 + 40u + GIVEUP_MS - 1u;
	service();
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK(ep[e].abort_calls == 0);
	}
	tick++;
	service();
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK(ep[e].aborts == 1);
	}
	CHECK(watchdog_counts(1u, 1u, 1u));

	/* Unplugged with transfers in flight: CDC treats "not configured" as
	 * unavailable, not as a stall; the HID gates flush once and then rest. */
	world_reset(t0);
	CHECK(submit_all() == 0);
	hUsbDevice.dev_state = 0u;
	for (int i = 0; i < 200; i++) {
		tick++;
		service();
	}
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK(ep[e].abort_calls == ((e == EP_CDC) ? 0 : 1));
	}
	CHECK(watchdog_counts(0u, 1u, 1u));
	CHECK(invariants_ok());
	return 0;
}

/* Arm-before-submit: a DataIn that fires before the send function returns must
 * leave the gate ready, not stranded until the watchdog flushes it. */
static int case_fast_completion_keeps_flowing(void)
{
	static const uint8_t payload[4] = {1u, 2u, 3u, 4u};

	world_reset(0xFFFFFFC0u);	/* runs across the tick wrap as well */
	for (int e = 0; e < EP_COUNT; e++) {
		ep[e].fast_complete = 1;
	}
	for (int i = 0; i < 120; i++) {
		fake_snapshot.button_bits[0] ^= 1u;
		CHECK(usb_reporter_vendor_hid_enqueue(payload, sizeof(payload)) != 0u);
		CHECK(usb_reporter_cdc_enqueue_low(payload, sizeof(payload)) != 0u);
		service();
		tick++;
	}
	CHECK(quiet());
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK(ep[e].sends >= ((e == EP_TOUCH) ? 40 : 118));
	}
	return 0;
}

/* ---- CDC orphan class-BUSY ---------------------------------------------- */
/* The class TxState is BUSY although the reporter owns no transfer: its gate is
 * ready and its watchdog disarmed. However that came about (the gate was
 * re-idled under a transfer, or the class was driven from elsewhere), nothing
 * but the CDC watchdog can clear it, and CDC only evaluates that watchdog while
 * it has something to send. Only CDC is under test here: the HID endpoints
 * complete normally. */
static const uint8_t cdc_payload[4] = {1u, 2u, 3u, 4u};

static void complete_all_but_cdc(void)
{
	for (int e = 0; e < EP_COUNT; e++) {
		if (e != EP_CDC) {
			fake_complete(e);
		}
	}
}

static int cdc_orphan_busy_appears(void)
{
	ep[EP_CDC].busy = 1;
	CHECK(usb_reporter_cdc_enqueue_low(cdc_payload, sizeof(cdc_payload)) != 0u);
	return 0;
}

/* The reporter's own view of an orphan BUSY: gate still ready, watchdog in the
 * given state. The fixture shares the reporter's translation unit. */
static int cdc_orphan_watchdog_is(uint8_t armed, uint32_t start_tick)
{
#ifdef USB_TEST_HAVE_CDC_ARMED_FLAG
	return (cdc_in_ready == 1u) && (cdc_in_watchdog_armed == armed) &&
			(cdc_in_flight_start_tick == start_tick);
#else
	/* Revision without the flag (FW_TEST_REV): behavioural checks only. */
	(void)armed; (void)start_tick;
	return 1;
#endif
}

/* From the first sight of an orphan BUSY at the current tick, serviced every
 * millisecond like the UsbTx task does: armed once and timed from that first
 * sight (a start tick refreshed per pass would never expire), no abort before
 * the give-up time, exactly one at it, and the waiting packet leaves in the
 * same pass. */
static int cdc_orphan_busy_times_out(void)
{
	const uint32_t t0 = tick;
	const int sends = ep[EP_CDC].sends;
	const int aborts = ep[EP_CDC].aborts;

	for (uint32_t ms = 0u; ms < GIVEUP_MS; ms++) {
		complete_all_but_cdc();
		tick = t0 + ms;
		service();
		CHECK((ep[EP_CDC].sends == sends) && (ep[EP_CDC].busy != 0));
		CHECK((ep[EP_CDC].abort_calls == aborts) && (ep[EP_CDC].aborts == aborts));
		CHECK(cdc_orphan_watchdog_is(1u, t0));
	}
	complete_all_but_cdc();
	tick = t0 + GIVEUP_MS;
	service();
	CHECK((ep[EP_CDC].abort_calls == aborts + 1) && (ep[EP_CDC].aborts == aborts + 1));
	CHECK(ep[EP_CDC].aborts_idle == 0);
	CHECK((ep[EP_CDC].sends == sends + 1) && (ep[EP_CDC].busy != 0));
	return 0;
}

/* CDC traffic for n passes, everything completing normally: one packet each. */
static int cdc_stream(int n)
{
	const int sends = ep[EP_CDC].sends;

	for (int i = 0; i < n; i++) {
		fake_complete_all();
		CHECK(usb_reporter_cdc_enqueue_low(cdc_payload, sizeof(cdc_payload)) != 0u);
		tick++;
		service();
	}
	fake_complete_all();
	CHECK(ep[EP_CDC].sends == sends + n);
	return 0;
}

static int case_cdc_orphan_class_busy(uint32_t t0)
{
	usb_cdc_tx_stats_t cdc;

	world_reset(t0);
	CHECK(cdc_orphan_watchdog_is(0u, 0u));
	CHECK(cdc_orphan_busy_appears() == 0);
	CHECK(cdc_orphan_busy_times_out() == 0);
	CHECK(watchdog_counts(1u, 0u, 0u));

	/* One give-up, with the latency measured from the first sight. */
	usb_reporter_cdc_stats_snapshot(&cdc, NULL, NULL);
	CHECK((cdc.tx_giveup_count == 1u) && (cdc.tx_ok_count == 1u));
	CHECK((cdc.last_tx_latency_ms == GIVEUP_MS) && (cdc.max_tx_latency_ms == GIVEUP_MS));

	/* The stream resumes, and one recovery was all it took: the old arm does
	 * not fire again. */
	CHECK(cdc_stream((int)GIVEUP_MS + 10) == 0);
	CHECK(watchdog_counts(1u, 0u, 0u));
	usb_reporter_cdc_stats_snapshot(&cdc, NULL, NULL);
	CHECK((cdc.tx_giveup_count == 1u) && (cdc.max_tx_latency_ms == GIVEUP_MS));
	for (int e = 0; e < EP_COUNT; e++) {
		CHECK(ep[e].abort_calls == ((e == EP_CDC) ? 1 : 0));
	}
	CHECK(invariants_ok());
	return 0;
}

/* "A completion raced the observed BUSY": the class state is read as BUSY, the
 * DataIn completion lands (and disarms), and the reporter then arms against a
 * transfer that no longer exists. That stale arm must be dropped at the next
 * pass - no abort of the idle endpoint, no give-up, no stall - and must not
 * shorten the timeout of a later orphan BUSY.
 * Raced passes: the first sight, a later sight with the watchdog already armed,
 * and the sight at the give-up time itself. Injection points: 0 = right after
 * the class state was read, k = the k-th critical-section exit of the pass (the
 * masked watchdog snapshot is one of them). An exit AFTER the snapshot of an
 * EXPIRED arm is the accepted residual race of
 * case_completion_races_expired_abort() and is not swept here. */
static int cdc_orphan_busy_seen_until(uint32_t t0, uint32_t raced_ms)
{
	world_reset(t0);
	CHECK(cdc_orphan_busy_appears() == 0);
	if (raced_ms != 0u) {
		service();	/* first sight at t0 arms */
		CHECK(cdc_orphan_watchdog_is(1u, t0));
		complete_all_but_cdc();
		tick = t0 + raced_ms;
	}
	return 0;
}

static int case_cdc_orphan_busy_completion_race(void)
{
	/* Far from 0 on purpose: the completion handler zeroes the start tick. */
	const uint32_t t0 = 100000u;
	static const uint32_t raced_ms[] = {0u, 7u, GIVEUP_MS};
	int masked_exits = 0;
	int stale_after_exit = 0;

	for (size_t v = 0u; v < sizeof(raced_ms) / sizeof(raced_ms[0]); v++) {
		int exits = 0;

		if (raced_ms[v] < GIVEUP_MS) {
			CHECK(cdc_orphan_busy_seen_until(t0, raced_ms[v]) == 0);
			inject_completion(0, 0);
			service();
			exits = cs_exits;
			masked_exits += exits;
		}

		for (int k = 0; k <= exits; k++) {
			int stale;

			CHECK(cdc_orphan_busy_seen_until(t0, raced_ms[v]) == 0);
			if (k == 0) {
				ready_inject_ep = EP_CDC;
			} else {
				inject_completion(EP_CDC, k);
			}
			service();
			CHECK(((k == 0) ? ready_injected : cs_injected) == 1);
			/* The orphan transfer is gone. A completion that came before the
			 * class state was read lets the packet out in this very pass. */
			CHECK((ep[EP_CDC].sends <= 1) && (ep[EP_CDC].busy == ep[EP_CDC].sends));
			CHECK(no_recovery());
			stale = (ep[EP_CDC].sends == 0) && cdc_orphan_watchdog_is(1u, tick);
			if (k == 0) {
				CHECK(stale);	/* armed against nothing: the hazard under test */
			} else {
				stale_after_exit += stale;
			}

			/* Dropped at the next pass: the waiting packet goes out at once... */
			complete_all_but_cdc();
			tick++;
			service();
			CHECK((ep[EP_CDC].sends == 1) && (ep[EP_CDC].busy != 0));
			CHECK(no_recovery());
			/* ...the stale arm never fires, however long the stream runs... */
			CHECK(cdc_stream((int)GIVEUP_MS + 10) == 0);
			CHECK(no_recovery());
			CHECK(cdc_orphan_watchdog_is(0u, 0u));
			/* ...and a later orphan BUSY still gets its full timeout. */
			tick += 200u;
			CHECK(cdc_orphan_busy_appears() == 0);
			CHECK(cdc_orphan_busy_times_out() == 0);
			CHECK(watchdog_counts(1u, 0u, 0u));
			CHECK(invariants_ok());
		}
	}
	/* With a masked snapshot in the pass, a completion at its exit must be one
	 * of the stale-arm interleavings (a revision without one has no exits). */
	CHECK((masked_exits == 0) || (stale_after_exit >= 1));
	return 0;
}

int main(int argc, char **argv)
{
	int test = (argc > 1) ? atoi(argv[1]) : -1;

	switch (test) {
	case 0: return case_helper_truth_table();
	case 1: return case_fresh_completion_after_snapshot();
	case 2: return case_stranded_transfer(1000u);
	case 3: return case_abort_busy_retries();
	case 4: return case_stranded_transfer(0xFFFFFFF0u);
	case 5: return case_submitted_at_tick_zero();
	case 6: return case_completion_races_expired_abort();
	case 7: return case_idle_gates_never_abort();
	case 8: return case_fast_completion_keeps_flowing();
	case 9: return case_cdc_orphan_class_busy(1000u);
	case 10: return case_cdc_orphan_class_busy(0xFFFFFFF0u) || case_cdc_orphan_class_busy(0u);
	case 11: return case_cdc_orphan_busy_completion_race();
	default:
		fprintf(stderr, "unknown case %d\n", test);
		return 2;
	}
}
