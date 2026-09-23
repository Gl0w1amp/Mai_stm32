/* Host-native fixture for the keyboard HID report of usb_reporter.c: which keys
 * a 1P and a 2P board press, Select included, with and without an IO DLL's
 * heartbeat. No target hardware is involved.
 *
 * The complete usb_reporter.c is spliced in below and driven the way UsbTx_Task
 * drives it, one usb_reporter_service() pass per millisecond, against a fake
 * USB device that records every report submitted to the keyboard endpoint -
 * i.e. what Windows turns into key presses for segatools' GetAsyncKeyState().
 * The controller role comes from a fake USBD_GetControllerRole(), the getter of
 * the role that picked the USB PID. Firmware up to v1.6.2-beta.3 has no role
 * in the keyboard path; for it the runner splices button.c's keyboard_sheet. */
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
#define SERIAL_CMD_AUTO_SCAN 0x01u
#define SERIAL_DEBUG_STREAM_MODE_FOCUS 0u
#define SERIAL_DEBUG_STREAM_MODE_RAW_34 1u
#define SERIAL_COMMAND_TRANSPORT_CDC 0u
#define SERIAL_COMMAND_TRANSPORT_VENDOR_HID 1u
/* The CDC live stream is not under test; its frame builders produce nothing. */
#define serial_reports_build_live_state_frame(cmd, snap, buf, len) (0u)
#define serial_reports_build_touch_scan_frame(snap, buf, len) (0u)

typedef struct { uint8_t dev_state; } USBD_HandleTypeDef;
USBD_HandleTypeDef hUsbDevice;

enum { EP_CDC, EP_CUSTOM, EP_VENDOR, EP_KEYBOARD, EP_TOUCH, EP_COUNT };

#define KBD_LOG_MAX 4096
static uint32_t tick;
static int ep_busy[EP_COUNT];
static uint8_t kbd_log[KBD_LOG_MAX][14];
static int kbd_sends;

/* Role as usbd_desc.c holds it. role_flip != 0 makes every read return the
 * other role next time: a role change landing between any two reads. */
static uint8_t fake_role = 1u;
static int role_flip;
static int role_reads;

static uint8_t USBD_GetControllerRole(void)
{
	uint8_t role = fake_role;

	role_reads++;
	if (role_flip != 0) {
		fake_role = (uint8_t)((fake_role == 2u) ? 1u : 2u);
	}
	return role;
}

void usb_reporter_notify_cdc_in_complete(uint8_t cdc_ch);
void usb_reporter_notify_custom_hid_in_complete(void);
void usb_reporter_notify_vendor_hid_in_complete(void);
void usb_reporter_notify_keyboard_hid_in_complete(void);
void usb_reporter_notify_touch_hid_in_complete(void);

static void fake_complete_all(void)
{
	for (int e = 0; e < EP_COUNT; e++) {
		if (ep_busy[e] == 0) {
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
static uint8_t CDC_Transmit(uint8_t ch, uint8_t *b, uint16_t n) { (void)ch; (void)b; (void)n; return fake_send(EP_CDC); }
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
	if ((status == USBD_OK) && (n == sizeof(kbd_log[0])) && (kbd_sends < KBD_LOG_MAX)) {
		memcpy(kbd_log[kbd_sends], b, n);
		kbd_sends++;
	}
	return status;
}

/* FIRMWARE_MODULE */

/* ---- expected reports: HID Usage Tables, Keyboard/Keypad page 0x07 ------ */
/* segatools mai2io 1P default p1Btn1-8: 'W','E','D','C','X','Z','A','Q'. */
static const uint8_t rings_1p[8] = {
	0x1A, 0x08, 0x07, 0x06, 0x1B, 0x1D, 0x04, 0x14	/* W E D C X Z A Q */
};
/* segatools mai2io 2P default p2Btn1-8: VK_NUMPAD8 9 6 3 2 1 4 7. */
static const uint8_t rings_2p[8] = {
	0x60, 0x61, 0x5E, 0x5B,	/* Keypad 8 and Up, 9 and PageUp, 6 and Right, 3 and PageDn */
	0x5A, 0x59, 0x5C, 0x5F	/* Keypad 2 and Down, 1 and End, 4 and Left, 7 and Home */
};
/* button_bits[1] bits 0-5, the same on both boards: the pin names the input,
 * not the board. [io4] test/service/coin = F1/F2/F3 and [aime] scan = Enter
 * exist once per cabinet; PB10 is player 1's SELECT (p1Btn9 = '3') and PB11
 * player 2's (p2Btn9 = VK_MULTIPLY, Keypad *, scan code 0x37), whichever
 * board they are wired to. */
#define SELECT_1P_KEY 0x20u		/* Keyboard 3 and # */
#define SELECT_2P_KEY 0x55u		/* Keypad * */
static const uint8_t function_keys[6] = {
	0x3A, 0x3B, 0x3C, 0x28,	/* F1 F2 F3 Enter */
	SELECT_1P_KEY, SELECT_2P_KEY
};
#define FUNCTION_BITS 0x0Fu		/* bits 0-3: keys every release sent */
#define SELECT_1P_BIT 0x10u		/* bit 4, PB10 */
#define SELECT_2P_BIT 0x20u		/* bit 5, PB11 */
#define SELECT_1P_SLOT 12
#define SELECT_2P_SLOT 13
/* What firmware up to v1.6.2-beta.3 sent for bits 4 and 5; nothing reads it. */
#define OLD_F5 0x3Eu
#define OLD_F6 0x3Fu
#define ENTER_SLOT 11
#define ENTER_BIT 0x08u			/* button_bits[1] bit 3 */

/* ---- test world -------------------------------------------------------- */
static input_snapshot_t fake_snapshot;
static uint8_t heartbeat;

uint8_t input_snapshot_get_latest(input_snapshot_t *snapshot_out)
{
	*snapshot_out = fake_snapshot;
	return 1u;
}

static void world_reset(uint8_t role)
{
	memset(ep_busy, 0, sizeof(ep_busy));
	memset(&fake_snapshot, 0, sizeof(fake_snapshot));
	memset(kbd_log, 0xEE, sizeof(kbd_log));
	kbd_sends = 0;
	fake_role = role;
	role_flip = 0;
	role_reads = 0;
	heartbeat = 0u;
	hUsbDevice.dev_state = USBD_STATE_CONFIGURED;
	tick = 1000u;
	(void)usb_reporter_init();
	usb_reporter_reset();
}

/* UsbTx_Task: one pass per millisecond, IN completions between passes. */
static void run(uint32_t ms)
{
	while (ms-- > 0u) {
		fake_complete_all();
		/* The keyboard follows a heartbeat from any transport; the COM-port
		 * heartbeat only picks the CDC live stream, not under test here. */
#ifdef HAVE_CDC_HEARTBEAT_ARG
		usb_reporter_service(0u, SERIAL_DEBUG_STREAM_MODE_FOCUS, heartbeat, 0u, 0u, 0u);
#else
		usb_reporter_service(0u, SERIAL_DEBUG_STREAM_MODE_FOCUS, heartbeat, 0u, 0u);
#endif
		tick++;
	}
}

/* The keys the host holds after the buttons were held for a few passes. */
static const uint8_t *press(uint8_t bits0, uint8_t bits1)
{
	fake_snapshot.button_bits[0] = bits0;
	fake_snapshot.button_bits[1] = bits1;
	run(5u);
	return (kbd_sends > 0) ? kbd_log[kbd_sends - 1] : NULL;
}

/* Full report for the pressed bits: slot i carries key i or 0. */
static void expected(const uint8_t rings[8], uint8_t bits0, uint8_t bits1, uint8_t out[14])
{
	memset(out, 0, 14u);
	if (heartbeat != 0u) {
		out[ENTER_SLOT] = ((bits1 & ENTER_BIT) != 0u) ? function_keys[3] : 0u;
		return;
	}
	for (int i = 0; i < 8; i++) {
		out[i] = ((bits0 & (1u << i)) != 0u) ? rings[i] : 0u;
	}
	for (int i = 0; i < 6; i++) {
		out[8 + i] = ((bits1 & (1u << i)) != 0u) ? function_keys[i] : 0u;
	}
}

/* Every ring button and button_bits[1] bits 0-3 alone, all of them together,
 * and the release. Bits 4 and 5 (Select) have cases of their own, so that the
 * keys every release sent stay checkable on a pre-fix revision. */
static int check_role_map(const uint8_t rings[8])
{
	static const uint8_t none[14] = {0};
	uint8_t want[14];
	const uint8_t *got;

	for (int i = 0; i < 8; i++) {
		got = press((uint8_t)(1u << i), 0u);
		expected(rings, (uint8_t)(1u << i), 0u, want);
		CHECK((got != NULL) && (memcmp(got, want, 14u) == 0));
	}
	for (int i = 0; i < 4; i++) {
		got = press(0u, (uint8_t)(1u << i));
		expected(rings, 0u, (uint8_t)(1u << i), want);
		CHECK((got != NULL) && (memcmp(got, want, 14u) == 0));
	}
	got = press(0xFFu, FUNCTION_BITS);
	expected(rings, 0xFFu, FUNCTION_BITS, want);
	CHECK((got != NULL) && (memcmp(got, want, 14u) == 0));
	got = press(0u, 0u);
	CHECK((got != NULL) && (memcmp(got, none, 14u) == 0));
	return 0;
}

/* 1P, no IO DLL: the rings and F1 F2 F3 Enter byte for byte as every earlier
 * release sent them. Any role value but 2 is 1P, as the getter's normalisation
 * promises. */
static int case_1p_sends_the_segatools_1p_keys(void)
{
	static const uint8_t v162_all[14] = {
		0x1A, 0x08, 0x07, 0x06, 0x1B, 0x1D, 0x04, 0x14, 0x3A, 0x3B, 0x3C, 0x28, 0x00, 0x00
	};
	const uint8_t roles[3] = {1u, 0u, 0xFFu};

	for (int r = 0; r < 3; r++) {
		world_reset(roles[r]);
		CHECK(check_role_map(rings_1p) == 0);
		CHECK(memcmp(press(0xFFu, FUNCTION_BITS), v162_all, 14u) == 0);
	}
	return 0;
}

/* 2P, no IO DLL: segatools' 2P numpad keys, the shared function keys. */
static int case_2p_sends_the_segatools_2p_keys(void)
{
	static const uint8_t all_2p[14] = {
		0x60, 0x61, 0x5E, 0x5B, 0x5A, 0x59, 0x5C, 0x5F, 0x3A, 0x3B, 0x3C, 0x28, 0x00, 0x00
	};

	world_reset(2u);
	CHECK(check_role_map(rings_2p) == 0);
	CHECK(memcmp(press(0xFFu, FUNCTION_BITS), all_2p, 14u) == 0);
	/* Not a single 1P ring key, whatever is held. */
	for (int s = 0; s < kbd_sends; s++) {
		for (int k = 0; k < 14; k++) {
			CHECK(memchr(rings_1p, kbd_log[s][k], sizeof(rings_1p)) == NULL);
		}
	}
	return 0;
}

/* An IO DLL's heartbeat suppresses the key map on both boards; only the card
 * scan key passes, and it is the shared Enter on a 2P board too. The Select
 * keys are suppressed with the rest: the DLL delivers Select. */
static int case_heartbeat_passes_only_enter(uint8_t role)
{
	static const uint8_t none[14] = {0};
	const uint8_t *rings = (role == 2u) ? rings_2p : rings_1p;
	uint8_t want[14];
	const uint8_t *got;

	world_reset(role);
	heartbeat = 1u;
	CHECK(check_role_map(rings) == 0);
	got = press(0u, SELECT_1P_BIT);
	CHECK((got != NULL) && (memcmp(got, none, 14u) == 0));
	got = press(0u, SELECT_2P_BIT);
	CHECK((got != NULL) && (memcmp(got, none, 14u) == 0));
	got = press(0xFFu, 0x3Fu);
	expected(rings, 0xFFu, 0x3Fu, want);
	CHECK(want[ENTER_SLOT] == 0x28u);
	CHECK((got != NULL) && (memcmp(got, want, 14u) == 0));
	got = press(0xFFu, (uint8_t)(0x3Fu & ~ENTER_BIT));
	CHECK((got != NULL) && (memcmp(got, none, 14u) == 0));

	/* The key map comes back when the heartbeat stops. */
	heartbeat = 0u;
	CHECK(press(0x01u, 0x00u)[0] == rings[0]);
	return 0;
}

/* Select follows the pin on either board: PB10 (bit 4) is player 1's SELECT,
 * '3' (p1Btn9), and PB11 (bit 5) player 2's, keypad '*' (p2Btn9). A board wired
 * with both gives each player theirs; both held list both usages. Firmware up
 * to v1.6.2-beta.3 sent F5/F6 here, which segatools does not read. */
static int case_select_follows_the_pin(uint8_t role)
{
	static const uint8_t none[14] = {0};
	const uint8_t *rings = (role == 2u) ? rings_2p : rings_1p;
	uint8_t want[14];
	const uint8_t *got;

	world_reset(role);
	memset(want, 0, sizeof(want));
	want[SELECT_1P_SLOT] = SELECT_1P_KEY;
	got = press(0u, SELECT_1P_BIT);
	CHECK((got != NULL) && (memcmp(got, want, 14u) == 0));

	memset(want, 0, sizeof(want));
	want[SELECT_2P_SLOT] = SELECT_2P_KEY;
	got = press(0u, SELECT_2P_BIT);
	CHECK((got != NULL) && (memcmp(got, want, 14u) == 0));

	want[SELECT_1P_SLOT] = SELECT_1P_KEY;
	got = press(0u, SELECT_1P_BIT | SELECT_2P_BIT);
	CHECK((got != NULL) && (memcmp(got, want, 14u) == 0));

	/* Next to every other button, and released again. */
	got = press(0xFFu, 0x3Fu);
	expected(rings, 0xFFu, 0x3Fu, want);
	CHECK((want[SELECT_1P_SLOT] == SELECT_1P_KEY) && (want[SELECT_2P_SLOT] == SELECT_2P_KEY));
	CHECK((got != NULL) && (memcmp(got, want, 14u) == 0));
	got = press(0u, 0u);
	CHECK((got != NULL) && (memcmp(got, none, 14u) == 0));

	for (int s = 0; s < kbd_sends; s++) {
		CHECK(memchr(kbd_log[s], OLD_F5, 14u) == NULL);
		CHECK(memchr(kbd_log[s], OLD_F6, 14u) == NULL);
	}
	return 0;
}

/* The role is read once per report. Here it changes between ANY two reads (on
 * the target it changes once, on SET_CONTROLLER_ROLE shortly before the reset):
 * every report still carries one whole map, and the change reaches the host. */
static int case_role_change_never_mixes_the_two_maps(void)
{
	uint8_t all_1p[14];
	uint8_t all_2p[14];
	int seen_1p = 0;
	int seen_2p = 0;

	world_reset(1u);
	expected(rings_1p, 0xFFu, 0x3Fu, all_1p);
	expected(rings_2p, 0xFFu, 0x3Fu, all_2p);
	CHECK(memcmp(press(0xFFu, 0x3Fu), all_1p, 14u) == 0);

	role_flip = 1;
	fake_snapshot.button_bits[0] = 0xFFu;
	fake_snapshot.button_bits[1] = 0x3Fu;
	run(200u);
	CHECK(role_reads > 0);
	for (int s = 0; s < kbd_sends; s++) {
		if (memcmp(kbd_log[s], all_1p, 14u) == 0) {
			seen_1p++;
		} else if (memcmp(kbd_log[s], all_2p, 14u) == 0) {
			seen_2p++;
		} else {
			fprintf(stderr, "report %d mixes the maps\n", s);
			return 1;
		}
	}
	CHECK((seen_1p > 1) && (seen_2p > 0));
	return 0;
}

int main(int argc, char **argv)
{
	int test = (argc > 1) ? atoi(argv[1]) : -1;

	switch (test) {
	case 0: return case_1p_sends_the_segatools_1p_keys();
	case 1: return case_2p_sends_the_segatools_2p_keys();
	case 2: return case_heartbeat_passes_only_enter(1u);
	case 3: return case_heartbeat_passes_only_enter(2u);
	case 4: return case_role_change_never_mixes_the_two_maps();
	case 5: return case_select_follows_the_pin(1u);
	case 6: return case_select_follows_the_pin(2u);
	default:
		fprintf(stderr, "unknown case %d\n", test);
		return 2;
	}
}
