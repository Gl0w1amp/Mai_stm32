/* Host-native fixture for the CDC live stream of usb_reporter.c: which frame
 * the COM port carries, and when. No target hardware is involved.
 *
 * Real firmware spliced in below: the complete usb_reporter.c, the two frame
 * builders from serial_reports.c, the legacy ASCII handler ({STAT} {HALT}
 * {RSET}) and the heartbeat handler with its 300 ms hold from
 * serial_commands.c. Fakes: FreeRTOS queues, the tick, and a USB device that
 * records every packet submitted to CDC IN - i.e. what the program that opened
 * the COM port reads.
 *
 * The hosts are modelled on their sources:
 *  - the game in direct mode (no IO DLL) opens the COM port itself, sends
 *    {RSET} {HALT} ... {STAT} and parses "(" + 7 bytes + ")" touch frames;
 *  - the CDC IO DLLs (Affine_IO C v0.1.x, AffineLab C v1.1.0) open the COM
 *    port, send FF 11 heartbeats on it, never {STAT}, and parse FF 01 frames;
 *  - the Rust IO DLL sends the same FF 11 every 100 ms over vendor HID and does
 *    not open the COM port at all.
 * The handler is told the transport: a heartbeat on the COM port also clears
 * touch scan (the port's owner reads FF 01 frames) and alone selects the FF 01
 * stream, one over vendor HID does neither. Heartbeats come over vendor HID here
 * unless a case says otherwise. A heartbeat and {STAT} {HALT} {RSET} also end
 * debug mode on revisions that have that, so the real helpers come along;
 * leaving debug mode touches the LED engine and the raw-debug HID, stubbed. */
#include <stdint.h>
#include <stddef.h>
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

typedef struct { uint8_t dev_state; } USBD_HandleTypeDef;
USBD_HandleTypeDef hUsbDevice;
/* The 1P key map. Firmware up to v1.6.2-beta.3 reads it from this global
 * (button.c); later firmware has its own per-role table and asks for the role
 * that picked the USB PID, which is 1P here. Slots 12/13 are that old table's
 * F5/F6 (now the Select keys); this fixture compares slots 0, 2, 8 and 11 only,
 * which every version maps alike. */
static const uint8_t keymap_1p[14] = {
	0x1A, 0x08, 0x07, 0x06, 0x1B, 0x1D, 0x04, 0x14, 0x3A, 0x3B, 0x3C, 0x28, 0x3E, 0x3F
};
uint8_t keyboard_sheet[14];
static uint8_t USBD_GetControllerRole(void) { return 1u; }
volatile uint8_t touch_scan_flag = 0;
uint8_t player = 1;

enum { EP_CDC, EP_CUSTOM, EP_VENDOR, EP_KEYBOARD, EP_TOUCH, EP_COUNT };

#define CDC_LOG_MAX 4096
typedef struct {
	uint16_t len;
	uint8_t data[64];
} cdc_packet_t;

static uint32_t tick;
static int ep_busy[EP_COUNT];
static int cdc_blocked;		/* the host stopped reading the COM port */
static cdc_packet_t cdc_log[CDC_LOG_MAX];
static int cdc_log_count;
static int cdc_log_overflow;
static uint8_t kbd_last[14];
static int kbd_sends;

void usb_reporter_notify_cdc_in_complete(uint8_t cdc_ch);
void usb_reporter_notify_custom_hid_in_complete(void);
void usb_reporter_notify_vendor_hid_in_complete(void);
void usb_reporter_notify_keyboard_hid_in_complete(void);
void usb_reporter_notify_touch_hid_in_complete(void);

static void fake_complete_all(void)
{
	for (int e = 0; e < EP_COUNT; e++) {
		if ((ep_busy[e] == 0) || ((e == EP_CDC) && (cdc_blocked != 0))) {
			continue;
		}
		ep_busy[e] = 0;
		switch (e) {
		case EP_CDC: usb_reporter_notify_cdc_in_complete(0u); break;
		case EP_CUSTOM: usb_reporter_notify_custom_hid_in_complete(); break;
		case EP_VENDOR: usb_reporter_notify_vendor_hid_in_complete(); break;
		case EP_KEYBOARD: usb_reporter_notify_keyboard_hid_in_complete(); break;
		default: usb_reporter_notify_touch_hid_in_complete(); break;
		}
	}
}

static uint8_t fake_ready(int e) { return (uint8_t)(ep_busy[e] == 0); }

static uint8_t fake_send(int e)
{
	if (ep_busy[e] != 0) {
		return USBD_BUSY;
	}
	ep_busy[e] = 1;
	return USBD_OK;
}

static uint8_t fake_abort(int e) { ep_busy[e] = 0; return USBD_OK; }

static uint32_t HAL_GetTick(void) { return tick; }
static uint32_t critical_section_enter(void) { return 0u; }
static void critical_section_exit(uint32_t primask) { (void)primask; }
static uint8_t capsense_sim_is_enabled(void) { return 0u; }
static uint8_t UsbTxGuard_Take(uint32_t timeout_ms) { (void)timeout_ms; return 1u; }
static void UsbTxGuard_Give(void) {}

static uint8_t CDC_TransmitReady(uint8_t ch) { (void)ch; return fake_ready(EP_CDC); }
static uint8_t CDC_AbortTx(uint8_t ch) { (void)ch; return fake_abort(EP_CDC); }
static uint8_t CDC_Transmit(uint8_t ch, uint8_t *b, uint16_t n)
{
	uint8_t status = fake_send(EP_CDC);

	(void)ch;
	if (status == USBD_OK) {
		if ((cdc_log_count < CDC_LOG_MAX) && (n <= sizeof(cdc_log[0].data))) {
			cdc_log[cdc_log_count].len = n;
			memcpy(cdc_log[cdc_log_count].data, b, n);
			cdc_log_count++;
		} else {
			cdc_log_overflow++;
		}
	}
	return status;
}
static uint8_t mai2_hid_custom_ready(void) { return fake_ready(EP_CUSTOM); }
static uint8_t mai2_hid_custom_send_report(uint8_t *b, uint16_t n) { (void)b; (void)n; return fake_send(EP_CUSTOM); }
static uint8_t mai2_hid_custom_abort(void) { return fake_abort(EP_CUSTOM); }
static uint8_t mai2_hid_vendor_ready(void) { return fake_ready(EP_VENDOR); }
static uint8_t mai2_hid_vendor_send_report(uint8_t *b, uint16_t n) { (void)b; (void)n; return fake_send(EP_VENDOR); }
static uint8_t mai2_hid_vendor_abort(void) { return fake_abort(EP_VENDOR); }
static uint8_t mai2_hid_touch_ready(void) { return fake_ready(EP_TOUCH); }
static uint8_t mai2_hid_touch_send_report(uint8_t *b, uint16_t n) { (void)b; (void)n; return fake_send(EP_TOUCH); }
static uint8_t mai2_hid_touch_abort(void) { return fake_abort(EP_TOUCH); }
static uint8_t USBD_HID_Keyboard_IsReady(USBD_HandleTypeDef *d) { (void)d; return fake_ready(EP_KEYBOARD); }
static uint8_t USBD_HID_Keyboard_AbortIn(USBD_HandleTypeDef *d) { (void)d; return fake_abort(EP_KEYBOARD); }
static uint8_t USBD_HID_Keybaord_SendReport(USBD_HandleTypeDef *d, uint8_t *b, uint16_t n)
{
	uint8_t status = fake_send(EP_KEYBOARD);

	(void)d;
	if ((status == USBD_OK) && (n == sizeof(kbd_last))) {
		memcpy(kbd_last, b, n);
		kbd_sends++;
	}
	return status;
}

/* Debug mode, as the Hub sets it (TO_DEBUG_MODE writes these two). */
volatile uint8_t debug_flag;
volatile uint8_t debug_stream_mode;
#define LED_MODE_AUTO 0u
static void mai2_hid_raw_debug_reset(void) {}
static uint8_t LED_StateLock(void) { return 1u; }
static void LED_StateUnlock(void) {}
static uint8_t LED_SetMode(uint8_t mode, uint32_t now) { (void)mode; (void)now; return 1u; }

/* FIRMWARE_MODULE */

/* ---- test world -------------------------------------------------------- */
#define HB_PERIOD_MS 100u	/* AFFINE_HEARTBEAT_INTERVAL_MS of the IO DLLs */

static input_snapshot_t fake_snapshot;
static uint8_t benchmark_quiet;
static uint32_t hb_period;	/* 0 = no host sends heartbeats */
static uint8_t hb_on_com_port;	/* 1 = the heartbeat sender owns the COM port */
static uint32_t hb_last;
static int hb_inactive_passes;	/* passes of a heartbeat run that saw it inactive */

uint8_t input_snapshot_get_latest(input_snapshot_t *snapshot_out)
{
	*snapshot_out = fake_snapshot;
	return 1u;
}

static void set_touch(int channel, int on)
{
	uint8_t mask = (uint8_t)(1u << (channel % 8));

	if (on != 0) {
		fake_snapshot.touch_bits[channel / 8] |= mask;
	} else {
		fake_snapshot.touch_bits[channel / 8] &= (uint8_t)~mask;
	}
}

static void world_reset(uint32_t t0)
{
	memset(ep_busy, 0, sizeof(ep_busy));
	memset(&fake_snapshot, 0, sizeof(fake_snapshot));
	memset(kbd_last, 0xEE, sizeof(kbd_last));
	memcpy(keyboard_sheet, keymap_1p, sizeof(keyboard_sheet));
	cdc_blocked = cdc_log_count = cdc_log_overflow = kbd_sends = 0;
	debug_flag = 0u;
	debug_stream_mode = SERIAL_DEBUG_STREAM_MODE_FOCUS;
	benchmark_quiet = 0u;
	hb_period = 0u;
	hb_on_com_port = 0u;
	hb_inactive_passes = 0;
	touch_scan_flag = 0u;
	hUsbDevice.dev_state = USBD_STATE_CONFIGURED;
	tick = t0;
	/* End a heartbeat hold left over from the previous world. Its deadline is
	 * moved rather than the tick: revisions without the expiry latch would see
	 * the old deadline ahead of them again once the tick is set back to t0. */
	heart_beat_deadline_ms = t0;
	(void)heart_beat_active();
#ifdef HAVE_CDC_HEARTBEAT
	heart_beat_cdc_deadline_ms = t0;
	(void)heart_beat_cdc_active();
#endif
	(void)usb_reporter_init();
	usb_reporter_reset();
	/* Touch on the first and the last channel, buttons in both bytes: every
	 * field of both frame formats is non-zero somewhere. */
	set_touch(0, 1);
	set_touch(33, 1);
	fake_snapshot.button_bits[0] = 0xA5u;
	fake_snapshot.button_bits[1] = 0x21u;
}

/* A host sends FF 11 00 10; the dispatcher passes the frame's transport on. */
static void heartbeat(void)
{
	static const uint8_t frame[4] = {0xFFu, 0x11u, 0x00u, 0x10u};
	serial_command_context_t ctx;

	memset(&ctx, 0, sizeof(ctx));
	ctx.data = frame;
	ctx.len = (uint8_t)sizeof(frame);
#ifdef HAVE_CTX_TRANSPORT
	ctx.transport = (hb_on_com_port != 0u) ? (uint8_t)SERIAL_COMMAND_TRANSPORT_CDC :
			(uint8_t)SERIAL_COMMAND_TRANSPORT_VENDOR_HID;
#endif
	handle_serial_cmd_heart_beat(&ctx);
}

static void heartbeats_start(void)
{
	hb_period = HB_PERIOD_MS;
	hb_last = tick - HB_PERIOD_MS;
}

/* One heartbeat now, then none until heartbeats_resume(): a window of up to
 * 200 ms stays inside the 300 ms hold without a heartbeat landing in it (a
 * heartbeat also ends debug mode). */
static uint32_t heartbeats_pause(void)
{
	uint32_t period = hb_period;

	if (period != 0u) {
		heartbeat();
		hb_last = tick;
		hb_period = 0u;
	}
	return period;
}

static void heartbeats_resume(uint32_t period)
{
	if (period != 0u) {
		hb_period = period;
		hb_last = tick - period;
	}
}

/* The program that owns the COM port writes a legacy ASCII command. */
static void com_port_writes(const char *cmd)
{
	serial_commands_process_legacy_ascii((const uint8_t *)cmd, 6u);
}

/* UsbTx_Task, one pass per millisecond, with the argument wiring of
 * app_freertos.c (pinned by the Python source test). */
static void run(uint32_t ms)
{
	while (ms-- > 0u) {
		if ((hb_period != 0u) && ((uint32_t)(tick - hb_last) >= hb_period)) {
			heartbeat();
			hb_last = tick;
		}
		fake_complete_all();
		if ((hb_period != 0u) && (heart_beat_active() == 0u)) {
			hb_inactive_passes++;
		}
#ifdef HAVE_CDC_HEARTBEAT
		usb_reporter_service(debug_flag, debug_stream_mode,
				heart_beat_active(), heart_beat_cdc_active(),
				touch_scan_flag, benchmark_quiet);
#else
		usb_reporter_service(debug_flag, debug_stream_mode,
				heart_beat_active(), touch_scan_flag, benchmark_quiet);
#endif
		tick++;
	}
}

/* ---- what the COM port reader sees -------------------------------------- */
enum { F_ASCII, F_BINARY, F_ECHO, F_OTHER, F_KINDS };

static void expected_touch(uint8_t packed[7])
{
	memset(packed, 0, 7u);
	for (int ch = 0; ch < 34; ch++) {
		if ((fake_snapshot.touch_bits[ch / 8] & (1u << (ch % 8))) != 0u) {
			packed[ch / 5] |= (uint8_t)(1u << (ch % 5));
		}
	}
}

static int frame_kind(const cdc_packet_t *p)
{
	if ((p->len == 9u) && (p->data[0] == 0x28u) && (p->data[8] == 0x29u)) {
		return F_ASCII;
	}
	if ((p->len == 14u) && (p->data[0] == 0xFFu) && (p->data[1] == 0x01u) &&
			(p->data[2] == 0x0Au)) {
		return F_BINARY;
	}
	if ((p->len == 6u) && (p->data[0] == 0x28u) && (p->data[5] == 0x29u)) {
		return F_ECHO;
	}
	return F_OTHER;
}

static int count_kind(int from, int kind)
{
	int n = 0;

	for (int i = from; i < cdc_log_count; i++) {
		n += (frame_kind(&cdc_log[i]) == kind);
	}
	return n;
}

/* Every packet since `from` is a well-formed frame of `kind` that carries the
 * current snapshot, and none of them starts a binary frame where an ASCII
 * reader would have to skip it (or the other way round). */
static int only_kind(int from, int kind)
{
	uint8_t touch[7];

	expected_touch(touch);
	for (int i = from; i < cdc_log_count; i++) {
		const cdc_packet_t *p = &cdc_log[i];

		CHECK(frame_kind(p) == kind);
		if (kind == F_ASCII) {
			CHECK(memcmp(&p->data[1], touch, 7u) == 0);
		} else if (kind == F_BINARY) {
			CHECK(p->data[3] == (fake_snapshot.button_bits[0] & 0x0Fu));
			CHECK(p->data[4] == (fake_snapshot.button_bits[0] & 0xF0u));
			CHECK(p->data[5] == fake_snapshot.button_bits[1]);
			CHECK(memcmp(&p->data[6], touch, 7u) == 0);
			CHECK(p->data[13] == serial_checksum_sum(p->data, 13u));
		}
	}
	CHECK(cdc_log_overflow == 0);
	return 0;
}

/* One frame per USB_REPORTER_CDC_LIVE_INTERVAL_MS, give or take the edges. */
static int full_rate(int from, uint32_t ms)
{
	int frames = cdc_log_count - from;
	int nominal = (int)(ms / USB_REPORTER_CDC_LIVE_INTERVAL_MS);

	CHECK((frames >= nominal - 1) && (frames <= nominal + 1));
	return 0;
}

/* The game's start-up on the COM port, with one ratio and one sensitivity
 * command standing for the 136 of them (tests/native/legacy_ascii_test.c has
 * the full sequence). Their echoes share CDC IN with the live stream. */
static int game_takes_the_port(void)
{
	int mark = cdc_log_count;

	com_port_writes("{RSET}");
	com_port_writes("{HALT}");
	com_port_writes("{LAr2}");
	com_port_writes("{LAk2}");
	CHECK(touch_scan_flag == 0u);
	com_port_writes("{STAT}");
	CHECK(touch_scan_flag == 1u);
	run(4u);
	CHECK(count_kind(mark, F_ECHO) == 2);
	CHECK(memcmp(cdc_log[mark].data, "(LAr2)", 6u) == 0);
	CHECK(memcmp(cdc_log[mark + 1].data, "(LAk2)", 6u) == 0);
	return 0;
}

/* THE DEFECT. The game owns the COM port and streams ASCII touch frames; then
 * something starts sending heartbeats (the Rust IO DLL over vendor HID, a
 * diagnostic tool). v1.3.0 and later switched the port to FF 01 frames for as
 * long as the heartbeats kept coming: the game lost touch. */
static int case_heartbeat_does_not_take_the_port_from_the_game(void)
{
	int mark;

	world_reset(1000u);
	CHECK(game_takes_the_port() == 0);
	mark = cdc_log_count;
	run(100u);
	CHECK(only_kind(mark, F_ASCII) == 0);
	CHECK(full_rate(mark, 100u) == 0);

	heartbeats_start();
	mark = cdc_log_count;
	run(1000u);
	CHECK(hb_inactive_passes == 0);		/* the heartbeat really was active */
	CHECK(count_kind(mark, F_BINARY) == 0);
	CHECK(only_kind(mark, F_ASCII) == 0);
	CHECK(full_rate(mark, 1000u) == 0);

	/* The stream stays live, not just well-formed: a new touch state shows up. */
	set_touch(0, 0);
	set_touch(17, 1);
	run(2u);
	mark = cdc_log_count;
	run(200u);
	CHECK(hb_inactive_passes == 0);
	CHECK(only_kind(mark, F_ASCII) == 0);
	CHECK(full_rate(mark, 200u) == 0);
	return 0;
}

/* The CDC IO DLLs: heartbeats, never {STAT}. Unchanged: FF 01 frames with
 * buttons and touch for as long as the heartbeat hold lasts, then silence. */
static int case_heartbeat_without_touch_scan_streams_binary(void)
{
	int mark;

	world_reset(1000u);
	run(50u);
	CHECK(cdc_log_count == 0);		/* nobody asked for anything yet */

	hb_on_com_port = 1u;
	heartbeats_start();
	mark = cdc_log_count;
	run(1000u);
	CHECK(hb_inactive_passes == 0);
	CHECK(touch_scan_flag == 0u);
	CHECK(only_kind(mark, F_BINARY) == 0);
	CHECK(full_rate(mark, 1000u) == 0);

	set_touch(33, 0);
	fake_snapshot.button_bits[0] = 0x5Au;
	run(2u);
	mark = cdc_log_count;
	run(100u);
	CHECK(only_kind(mark, F_BINARY) == 0);

	/* The DLL goes away: the stream ends with the hold. */
	hb_period = 0u;
	run(HEART_BEAT_HOLD_MS + 2u);
	mark = cdc_log_count;
	run(200u);
	CHECK(cdc_log_count == mark);
	return 0;
}

/* The game alone. Unchanged: ASCII frames between {STAT} and {HALT}. */
static int case_touch_scan_without_heartbeat_streams_ascii(void)
{
	int mark;

	world_reset(1000u);
	run(50u);
	CHECK(cdc_log_count == 0);
	CHECK(game_takes_the_port() == 0);
	mark = cdc_log_count;
	run(1000u);
	CHECK(only_kind(mark, F_ASCII) == 0);
	CHECK(full_rate(mark, 1000u) == 0);

	com_port_writes("{HALT}");
	run(2u);
	mark = cdc_log_count;
	run(200u);
	CHECK(cdc_log_count == mark);
	return 0;
}

/* THE SECOND DEFECT. {HALT} and {RSET} end touch scan on a port the game still
 * holds open. While a vendor-HID heartbeat was active, 0c5a921 and earlier
 * then put FF 01 frames on that port every 2 ms: the heartbeat's owner never
 * reads the port, the game does, and it parses "(.......)" only. Now the port
 * stays quiet until {STAT}. */
static int case_halt_and_rset_leave_the_port_quiet(void)
{
	static const char *const release[2] = {"{HALT}", "{RSET}"};
	int mark;

	world_reset(1000u);
	CHECK(game_takes_the_port() == 0);
	heartbeats_start();
	for (int i = 0; i < 2; i++) {
		mark = cdc_log_count;
		run(300u);
		CHECK(only_kind(mark, F_ASCII) == 0);
		CHECK(full_rate(mark, 300u) == 0);

		com_port_writes(release[i]);
		CHECK(touch_scan_flag == 0u);
		run(4u);	/* a frame built before the command may still leave */
		mark = cdc_log_count;
		run(300u);
		CHECK(count_kind(mark, F_BINARY) == 0);
		CHECK(cdc_log_count == mark);

		com_port_writes("{STAT}");
		run(2u);
	}
	CHECK(hb_inactive_passes == 0);
	return 0;
}

/* Debug mode and the benchmark quiet period silence the live stream whoever
 * asked for it; the RAW_34 stream mode excludes the ASCII stream and leaves
 * the binary one alone. All unchanged, so this case passes on older revisions
 * too - which is why it never looks at the frame kind of "both". The binary
 * stream's host is a CDC IO DLL (heartbeats on the port), the other heartbeat
 * one over vendor HID. No heartbeat lands in the debug window: it would end
 * debug mode (case 12). */
static int case_stream_gating_is_unchanged(void)
{
	enum { HB_ONLY, SCAN_ONLY, BOTH, STATES };
	int mark;
	uint32_t period;

	for (int state = 0; state < STATES; state++) {
		world_reset(1000u);
		if (state != HB_ONLY) {
			CHECK(game_takes_the_port() == 0);
		}
		if (state != SCAN_ONLY) {
			hb_on_com_port = (uint8_t)(state == HB_ONLY);
			heartbeats_start();
		}
		run(50u);

		period = heartbeats_pause();
		debug_flag = 1u;
		run(2u);
		mark = cdc_log_count;
		run(200u);
		CHECK(cdc_log_count == mark);
		debug_flag = 0u;
		heartbeats_resume(period);

		benchmark_quiet = 1u;
		run(2u);
		mark = cdc_log_count;
		run(200u);
		CHECK(cdc_log_count == mark);
		benchmark_quiet = 0u;

		mark = cdc_log_count;
		run(100u);
		CHECK(full_rate(mark, 100u) == 0);
		CHECK(count_kind(mark, F_OTHER) + count_kind(mark, F_ECHO) == 0);
		if (state == HB_ONLY) {
			CHECK(only_kind(mark, F_BINARY) == 0);
		} else if (state == SCAN_ONLY) {
			CHECK(only_kind(mark, F_ASCII) == 0);
		}

		if (state != BOTH) {
			debug_stream_mode = SERIAL_DEBUG_STREAM_MODE_RAW_34;
			run(2u);
			mark = cdc_log_count;
			run(100u);
			if (state == HB_ONLY) {
				CHECK(only_kind(mark, F_BINARY) == 0);
				CHECK(full_rate(mark, 100u) == 0);
			} else {
				CHECK(cdc_log_count == mark);
			}
		}
		CHECK((state == SCAN_ONLY) || (hb_inactive_passes == 0));
	}
	return 0;
}

/* RAW_34 stream mode with debug mode off exists only for the instant between
 * the two stores of TO_DEBUG_MODE, but UsbTx_Task can run right there. A port
 * the game owns must not get a binary frame in that instant either. */
static int case_raw34_corner_never_sends_binary_to_the_game(void)
{
	int mark;

	world_reset(1000u);
	CHECK(game_takes_the_port() == 0);
	heartbeats_start();
	run(50u);
	debug_stream_mode = SERIAL_DEBUG_STREAM_MODE_RAW_34;
	run(2u);
	mark = cdc_log_count;
	run(200u);
	CHECK(hb_inactive_passes == 0);
	CHECK(count_kind(mark, F_BINARY) == 0);
	CHECK(cdc_log_count == mark);	/* and the ASCII exclusion still holds */
	return 0;
}

/* Rate limit, live-latest replacement and the CDC statistics: while the game
 * owns the port a heartbeat must make no difference at all. The same script
 * runs without and with heartbeats; the port must see the same bytes. The
 * script stalls the COM port reader for 20 ms (below the 50 ms give-up), during
 * which the outstanding live frame is refreshed in place and nothing queues. */
static int stalled_reader_script(int with_heartbeat, usb_cdc_tx_stats_t *stats)
{
	int mark;
	uint8_t touch[7];

	world_reset(0xFFFFFF00u);	/* runs across the tick wrap as well */
	CHECK(game_takes_the_port() == 0);
	if (with_heartbeat != 0) {
		heartbeats_start();
	}
	run(40u);

	cdc_blocked = 1;
	run(10u);
	set_touch(5, 1);
	run(10u);
	mark = cdc_log_count;
	cdc_blocked = 0;
	run(2u);
	/* Not a backlog: one frame per pass at most, and the first one out already
	 * carries the touch state of now, not of 20 ms ago. */
	CHECK((cdc_log_count > mark) && ((cdc_log_count - mark) <= 2));
	expected_touch(touch);
	CHECK(frame_kind(&cdc_log[mark]) == F_ASCII);
	CHECK(memcmp(&cdc_log[mark].data[1], touch, 7u) == 0);

	run(300u);
	CHECK((with_heartbeat == 0) || (hb_inactive_passes == 0));
	usb_reporter_cdc_stats_snapshot(stats, NULL, NULL);
	CHECK(stats->low_drop_count != 0u);	/* the stall really replaced frames */
	CHECK(stats->tx_giveup_count == 0u);
	return 0;
}

static int case_heartbeat_makes_no_difference_on_a_port_the_game_owns(void)
{
	static cdc_packet_t reference[CDC_LOG_MAX];
	usb_cdc_tx_stats_t without;
	usb_cdc_tx_stats_t with;
	int reference_count;

	CHECK(stalled_reader_script(0, &without) == 0);
	reference_count = cdc_log_count;
	memcpy(reference, cdc_log, sizeof(reference));

	CHECK(stalled_reader_script(1, &with) == 0);
	CHECK(cdc_log_count == reference_count);
	for (int i = 0; i < reference_count; i++) {
		CHECK(cdc_log[i].len == reference[i].len);
		CHECK(memcmp(cdc_log[i].data, reference[i].data, reference[i].len) == 0);
	}
	CHECK(memcmp(&with, &without, sizeof(with)) == 0);
	return 0;
}

/* The same stall on a port of a CDC IO DLL: the binary stream keeps its rate
 * limit and its live-latest replacement. Unchanged. */
static int case_binary_stream_keeps_rate_limit_and_live_latest(void)
{
	usb_cdc_tx_stats_t stats;
	uint8_t touch[7];
	int mark;

	world_reset(1000u);
	hb_on_com_port = 1u;
	heartbeats_start();
	run(40u);
	cdc_blocked = 1;
	run(10u);
	set_touch(5, 1);
	run(10u);
	mark = cdc_log_count;
	cdc_blocked = 0;
	run(2u);
	CHECK((cdc_log_count > mark) && ((cdc_log_count - mark) <= 2));
	expected_touch(touch);
	CHECK(frame_kind(&cdc_log[mark]) == F_BINARY);
	CHECK(memcmp(&cdc_log[mark].data[6], touch, 7u) == 0);

	mark = cdc_log_count;
	run(300u);
	CHECK(only_kind(mark, F_BINARY) == 0);
	CHECK(full_rate(mark, 300u) == 0);
	usb_reporter_cdc_stats_snapshot(&stats, NULL, NULL);
	CHECK((stats.low_drop_count != 0u) && (stats.tx_giveup_count == 0u));
	return 0;
}

/* DELIBERATELY UNCHANGED, pinned so that a change is a decision: a heartbeat
 * still suppresses the normal key mapping, touch scan or not. The IO DLL users
 * rely on it (the PC must not see key presses next to the DLL's buttons), and
 * touch_scan_flag is no proof that the keyboard is the button path: it stays
 * set after the game exits, and a game can read touch from the COM port while
 * an IO DLL delivers the buttons. */
static int case_heartbeat_still_suppresses_the_key_mapping(void)
{
	static const uint8_t none[14] = {0};
	uint8_t mapped[14] = {0};

	world_reset(1000u);
	fake_snapshot.button_bits[0] = 0x05u;
	fake_snapshot.button_bits[1] = 0x01u;
	mapped[0] = keymap_1p[0];
	mapped[2] = keymap_1p[2];
	mapped[8] = keymap_1p[8];

	CHECK(game_takes_the_port() == 0);
	run(10u);
	CHECK((kbd_sends >= 1) && (memcmp(kbd_last, mapped, sizeof(mapped)) == 0));

	heartbeats_start();
	run(10u);
	CHECK(memcmp(kbd_last, none, sizeof(none)) == 0);
	run(500u);
	CHECK(hb_inactive_passes == 0);
	CHECK(memcmp(kbd_last, none, sizeof(none)) == 0);

	/* Key 11 is the one key IO mode keeps. */
	fake_snapshot.button_bits[1] = 0x09u;
	run(10u);
	CHECK(kbd_last[11] == keymap_1p[11]);
	kbd_last[11] = 0u;
	CHECK(memcmp(kbd_last, none, sizeof(none)) == 0);

	/* The mapping comes back with the end of the hold. */
	hb_period = 0u;
	fake_snapshot.button_bits[1] = 0x01u;
	run(HEART_BEAT_HOLD_MS + 10u);
	CHECK(memcmp(kbd_last, mapped, sizeof(mapped)) == 0);
	return 0;
}

/* touch_scan_flag outlives the game: closing the COM port does not clear it, and
 * a game that is killed sends no {HALT}. A CDC IO DLL started afterwards on the
 * same power cycle opens the port and sends heartbeats ON it; it reads FF 01
 * frames only, so that heartbeat has to take the port back. A heartbeat over
 * vendor HID must not: there the game may still be reading. */
static int case_com_port_heartbeat_reclaims_the_port_after_a_game(void)
{
	int mark;

	world_reset(1000u);
	CHECK(game_takes_the_port() == 0);
	run(100u);
	CHECK(touch_scan_flag == 1u);

	/* Vendor-HID heartbeats: the flag and the ASCII stream stay. */
	heartbeats_start();
	mark = cdc_log_count;
	run(500u);
	CHECK(touch_scan_flag == 1u);
	CHECK(only_kind(mark, F_ASCII) == 0);

	/* The game is gone without a {HALT}; the hold runs out. */
	hb_period = 0u;
	run(HEART_BEAT_HOLD_MS + 2u);
	CHECK(touch_scan_flag == 1u);

	/* A CDC IO DLL opens the port and heartbeats on it. */
	hb_on_com_port = 1u;
	heartbeats_start();
	mark = cdc_log_count;
	run(1000u);
	CHECK(hb_inactive_passes == 0);
	CHECK(touch_scan_flag == 0u);
	CHECK(count_kind(mark, F_ASCII) == 0);
	CHECK(only_kind(mark, F_BINARY) == 0);
	CHECK(full_rate(mark, 1000u) == 0);

	/* A game that takes the port again gets its ASCII stream back. */
	hb_period = 0u;
	run(HEART_BEAT_HOLD_MS + 2u);
	CHECK(game_takes_the_port() == 0);
	mark = cdc_log_count;
	run(100u);
	CHECK(only_kind(mark, F_ASCII) == 0);
	return 0;
}

/* THE SECOND DEFECT as a user met it (setup C: the game opens the COM port
 * itself, the Rust IO DLL is loaded for buttons and LEDs). The DLL is up first
 * and heartbeats over vendor HID; then the game opens the port and runs its
 * touch-panel handshake, pacing every ratio/sensitivity command on its echo.
 * 0c5a921 and earlier streamed FF 01 frames on the port from the first
 * heartbeat on (frames nobody reads before the game opens the port are flushed
 * by the in-flight watchdog; the fake port records them all), so the handshake
 * found binary frames between its echoes. */
static int case_vendor_heartbeat_never_streams_binary_to_the_game(void)
{
	static const char *const handshake[] = {
		"{RSET}", "{HALT}", "{LAr2}", "{LAk2}", "{LBr2}", "{LBk2}"
	};
	int mark;

	world_reset(1000u);
	heartbeats_start();
	mark = cdc_log_count;
	run(500u);
	CHECK(hb_inactive_passes == 0);
	CHECK(count_kind(mark, F_BINARY) == 0);
	CHECK(cdc_log_count == mark);

	mark = cdc_log_count;
	for (size_t i = 0u; i < sizeof(handshake) / sizeof(handshake[0]); i++) {
		com_port_writes(handshake[i]);
		run(20u);
	}
	CHECK(count_kind(mark, F_BINARY) == 0);
	CHECK(count_kind(mark, F_ECHO) == 4);
	CHECK(cdc_log_count - mark == 4);	/* the echoes and nothing else */

	com_port_writes("{STAT}");
	run(2u);
	mark = cdc_log_count;
	run(500u);
	CHECK(hb_inactive_passes == 0);
	CHECK(only_kind(mark, F_ASCII) == 0);
	CHECK(full_rate(mark, 500u) == 0);
	return 0;
}

/* The binary stream follows the heartbeat on the COM port, not any heartbeat:
 * when only vendor HID heartbeats remain it ends with the COM-port hold, while
 * the key mapping stays suppressed (that follows any heartbeat, case 8). */
static int case_binary_stream_follows_the_com_port_heartbeat(void)
{
	int mark;

	world_reset(1000u);
	hb_on_com_port = 1u;
	heartbeats_start();
	mark = cdc_log_count;
	run(500u);
	CHECK(only_kind(mark, F_BINARY) == 0);
	CHECK(full_rate(mark, 500u) == 0);

	hb_on_com_port = 0u;
	run(HEART_BEAT_HOLD_MS + 2u);
	mark = cdc_log_count;
	run(500u);
	CHECK(hb_inactive_passes == 0);
	CHECK(cdc_log_count == mark);
	CHECK(kbd_last[0] == 0u);	/* button 0 held, not mapped */
	return 0;
}

/* Debug mode silences the COM port. A game session that starts while the Hub
 * has the board in debug mode ends it: a heartbeat (the IO DLL), or the game's
 * {RSET} / {HALT} / {STAT}. The game then gets its stream without anyone
 * sending EXIT_DEBUG_MODE. 0c5a921 and earlier kept debug mode, and the game's
 * port stayed silent until the Hub let go. */
static int case_game_session_ends_debug_mode(void)
{
	static const char *const starts[3] = {"{RSET}", "{HALT}", "{STAT}"};
	int mark;

	/* A heartbeat, over vendor HID, while the game already owns the port. */
	world_reset(1000u);
	CHECK(game_takes_the_port() == 0);
	debug_flag = 1u;
	debug_stream_mode = SERIAL_DEBUG_STREAM_MODE_RAW_34;
	run(2u);
	mark = cdc_log_count;
	run(100u);
	CHECK(cdc_log_count == mark);
	heartbeats_start();
	run(2u);
	CHECK(debug_flag == 0u);
	CHECK(debug_stream_mode == SERIAL_DEBUG_STREAM_MODE_FOCUS);
	mark = cdc_log_count;
	run(200u);
	CHECK(only_kind(mark, F_ASCII) == 0);
	CHECK(full_rate(mark, 200u) == 0);

	/* Each of the game's own start commands, no heartbeat at all. */
	for (int i = 0; i < 3; i++) {
		world_reset(1000u);
		debug_flag = 1u;
		com_port_writes(starts[i]);
		CHECK(debug_flag == 0u);
	}
	/* A ratio/sensitivity command alone is not one of them. */
	world_reset(1000u);
	debug_flag = 1u;
	com_port_writes("{LAr2}");
	CHECK(debug_flag == 1u);
	return 0;
}

int main(int argc, char **argv)
{
	int test = (argc > 1) ? atoi(argv[1]) : -1;

	switch (test) {
	case 0: return case_heartbeat_does_not_take_the_port_from_the_game();
	case 1: return case_heartbeat_without_touch_scan_streams_binary();
	case 2: return case_touch_scan_without_heartbeat_streams_ascii();
	case 3: return case_halt_and_rset_leave_the_port_quiet();
	case 4: return case_stream_gating_is_unchanged();
	case 5: return case_raw34_corner_never_sends_binary_to_the_game();
	case 6: return case_heartbeat_makes_no_difference_on_a_port_the_game_owns();
	case 7: return case_binary_stream_keeps_rate_limit_and_live_latest();
	case 8: return case_heartbeat_still_suppresses_the_key_mapping();
	case 9: return case_com_port_heartbeat_reclaims_the_port_after_a_game();
	case 10: return case_vendor_heartbeat_never_streams_binary_to_the_game();
	case 11: return case_binary_stream_follows_the_com_port_heartbeat();
	case 12: return case_game_session_ends_debug_mode();
	default:
		fprintf(stderr, "unknown case %d\n", test);
		return 2;
	}
}
