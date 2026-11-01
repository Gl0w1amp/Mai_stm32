/* Host-native fixture for the command transports: where a command's reply goes,
 * when a reset/jump command resets, and when debug mode is allowed. No target
 * hardware is involved.
 *
 * Real firmware spliced in below: the complete serial_protocol.c (byte-stream
 * parser, command queue), usb_reporter.c (queues, IN endpoints, live stream),
 * serial_reports.c (reply builders) and serial_commands.c (dispatch table and
 * every handler). Fakes: FreeRTOS queues and osDelay, the tick, the flash, LED
 * and capsense back ends, and a USB device that records every packet submitted
 * to CDC IN and every report submitted to vendor HID IN, with the tick of its
 * submit and of its IN completion.
 *
 * Time: world_pass() is one millisecond of the device - the host's periodic
 * traffic arrives, the host collects the IN endpoints it polls, UsbTx_Task makes
 * its pass. run() also gives Command_Task its turn every millisecond, the way
 * app_freertos.c drains the receive ring and dispatches (pinned by the Python
 * source test). A handler that calls osDelay() lets only the world run: it is
 * Command_Task that sleeps. Resets and jumps end in a longjmp back to the case.
 *
 * The hosts are modelled on their sources: boot_test.py --app-jump writes
 * FF 25 00 25 to the COM port and reads the ack there; the AffineLab C IO DLL
 * heartbeats on the COM port, reads FF 01 frames and asks for board info there;
 * the Universals Hub and the Rust IO DLL use vendor HID only; the game in direct
 * mode opens the COM port itself ({RSET} {HALT} ... {STAT}). */
#define __USE_MINGW_SETJMP_NON_SEH
#include <setjmp.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d [tick %lu]: %s\n", __LINE__, (unsigned long)tick, #x); return 1; } } while (0)

static uint32_t tick;
static void world_pass(void);

/* ---- FreeRTOS / CMSIS-RTOS fakes ---------------------------------------- */
typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef uint32_t TickType_t;
typedef void *TaskHandle_t;
typedef void *osThreadId;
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
static void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken) { (void)task; (void)woken; }

/* Command_Task sleeps; the world (UsbTx_Task and the host) runs on. */
static uint32_t os_delay_ms;
static void osDelay(uint32_t ms)
{
	os_delay_ms += ms;
	while (ms-- > 0u) {
		world_pass();
	}
}

/* ---- HAL / core fakes ---------------------------------------------------- */
enum { EV_NONE, EV_DISABLE_IRQ, EV_PREPARE, EV_RESET, EV_DFU, EV_BOOTLOADER };
#define EVENT_MAX 16
static int events[EVENT_MAX];
static int event_count;
static void event(int e) { if (event_count < EVENT_MAX) { events[event_count++] = e; } }

static jmp_buf reset_jmp;
static uint32_t reset_tick;

static uint32_t HAL_GetTick(void) { return tick; }
static uint32_t HAL_GetUIDw0(void) { return 0x11223344u; }
static uint32_t HAL_GetUIDw1(void) { return 0x55667788u; }
static uint32_t HAL_GetUIDw2(void) { return 0x99AABBCCu; }
static void __disable_irq(void) { event(EV_DISABLE_IRQ); }
static _Noreturn void NVIC_SystemReset(void) { event(EV_RESET); reset_tick = tick; longjmp(reset_jmp, EV_RESET); }
static uint32_t critical_section_enter(void) { return 0u; }
static void critical_section_exit(uint32_t primask) { (void)primask; }
uint32_t SystemCoreClock = 170000000u;

/* ---- USB device fake ----------------------------------------------------- */
#define USBD_OK 0u
#define USBD_BUSY 1u
#define USBD_FAIL 3u
#define USBD_STATE_CONFIGURED 3u
#define TOUCH_HID_REPORT_ID 0x31u

typedef struct { uint8_t dev_state; } USBD_HandleTypeDef;
USBD_HandleTypeDef hUsbDevice;
uint8_t keyboard_sheet[14];

enum { EP_CDC, EP_CUSTOM, EP_VENDOR, EP_KEYBOARD, EP_TOUCH, EP_COUNT };

#define LOG_MAX 2048
typedef struct {
	uint16_t len;
	uint8_t data[64];
	uint32_t submit_tick;
	uint32_t done_tick;	/* IN completion, 0 = none (yet) */
	int flushed;		/* aborted by the in-flight watchdog */
} in_packet_t;

static int ep_busy[EP_COUNT];
static uint32_t ep_submit_tick[EP_COUNT];
static uint32_t ep_latency[EP_COUNT];	/* ms from submit to IN completion, default 1 */
static int ep_unpolled[EP_COUNT];	/* the host does not collect this IN endpoint */
static int unpoll_ep = -1;		/* ...and collects this one again at unpoll_until */
static uint32_t unpoll_until;
static in_packet_t cdc_log[LOG_MAX], vendor_log[LOG_MAX];
static int cdc_count, vendor_count, custom_sends;

void usb_reporter_notify_cdc_in_complete(uint8_t cdc_ch);
void usb_reporter_notify_custom_hid_in_complete(void);
void usb_reporter_notify_vendor_hid_in_complete(void);
void usb_reporter_notify_keyboard_hid_in_complete(void);
void usb_reporter_notify_touch_hid_in_complete(void);

static void fake_complete_all(void)
{
	for (int e = 0; e < EP_COUNT; e++) {
		if ((ep_busy[e] == 0) || (ep_unpolled[e] != 0) ||
				((uint32_t)(tick - ep_submit_tick[e]) < ep_latency[e])) {
			continue;
		}
		ep_busy[e] = 0;
		switch (e) {
		case EP_CDC:
			cdc_log[cdc_count - 1].done_tick = tick;
			usb_reporter_notify_cdc_in_complete(0u);
			break;
		case EP_CUSTOM: usb_reporter_notify_custom_hid_in_complete(); break;
		case EP_VENDOR:
			vendor_log[vendor_count - 1].done_tick = tick;
			usb_reporter_notify_vendor_hid_in_complete();
			break;
		case EP_KEYBOARD: usb_reporter_notify_keyboard_hid_in_complete(); break;
		default: usb_reporter_notify_touch_hid_in_complete(); break;
		}
	}
}

static uint8_t fake_ready(int e) { return (uint8_t)(ep_busy[e] == 0); }

static uint8_t fake_send(int e, in_packet_t *log, int *count, const uint8_t *b, uint16_t n)
{
	if (ep_busy[e] != 0) {
		return USBD_BUSY;
	}
	ep_busy[e] = 1;
	ep_submit_tick[e] = tick;
	if ((log != NULL) && (*count < LOG_MAX) && (n <= 64u)) {
		memset(&log[*count], 0, sizeof(log[*count]));
		log[*count].len = n;
		memcpy(log[*count].data, b, n);
		log[*count].submit_tick = tick;
		(*count)++;
	}
	return USBD_OK;
}

static uint8_t fake_abort(int e, in_packet_t *log, int count)
{
	if ((ep_busy[e] != 0) && (log != NULL) && (count > 0)) {
		log[count - 1].flushed = 1;
	}
	ep_busy[e] = 0;
	return USBD_OK;
}

static uint8_t UsbTxGuard_Take(uint32_t timeout_ms) { (void)timeout_ms; return 1u; }
static void UsbTxGuard_Give(void) {}
static uint8_t capsense_sim_is_enabled(void) { return 0u; }
static uint8_t CDC_TransmitReady(uint8_t ch) { (void)ch; return fake_ready(EP_CDC); }
static uint8_t CDC_AbortTx(uint8_t ch) { (void)ch; return fake_abort(EP_CDC, cdc_log, cdc_count); }
static uint8_t CDC_Transmit(uint8_t ch, uint8_t *b, uint16_t n) { (void)ch; return fake_send(EP_CDC, cdc_log, &cdc_count, b, n); }
static uint8_t mai2_hid_custom_ready(void) { return fake_ready(EP_CUSTOM); }
static uint8_t mai2_hid_custom_send_report(uint8_t *b, uint16_t n)
{
	uint8_t status = fake_send(EP_CUSTOM, NULL, NULL, b, n);

	custom_sends += (status == USBD_OK);
	return status;
}
static uint8_t mai2_hid_custom_abort(void) { return fake_abort(EP_CUSTOM, NULL, 0); }
static uint8_t mai2_hid_vendor_ready(void) { return fake_ready(EP_VENDOR); }
static uint8_t mai2_hid_vendor_send_report(uint8_t *b, uint16_t n) { return fake_send(EP_VENDOR, vendor_log, &vendor_count, b, n); }
static uint8_t mai2_hid_vendor_abort(void) { return fake_abort(EP_VENDOR, vendor_log, vendor_count); }
static uint8_t mai2_hid_touch_ready(void) { return fake_ready(EP_TOUCH); }
static uint8_t mai2_hid_touch_send_report(uint8_t *b, uint16_t n) { return fake_send(EP_TOUCH, NULL, NULL, b, n); }
static uint8_t mai2_hid_touch_abort(void) { return fake_abort(EP_TOUCH, NULL, 0); }
static uint8_t USBD_HID_Keyboard_IsReady(USBD_HandleTypeDef *d) { (void)d; return fake_ready(EP_KEYBOARD); }
static uint8_t USBD_HID_Keyboard_AbortIn(USBD_HandleTypeDef *d) { (void)d; return fake_abort(EP_KEYBOARD, NULL, 0); }
static uint8_t USBD_HID_Keybaord_SendReport(USBD_HandleTypeDef *d, uint8_t *b, uint16_t n) { (void)d; return fake_send(EP_KEYBOARD, NULL, NULL, b, n); }

static int raw_debug_resets;
static void mai2_hid_raw_debug_reset(void) { raw_debug_resets++; }
static uint8_t mai2_hid_raw_debug_stream(const uint16_t *raw_values, uint8_t value_count) { (void)raw_values; (void)value_count; return 1u; }
static uint16_t USBD_GetControllerPid(void) { return 0x52A5u; }
static int role_sets;
static void USBD_SetControllerRole(uint8_t role) { (void)role; role_sets++; }
/* The keyboard HID key map follows the enumerated role; 1P here. */
static uint8_t USBD_GetControllerRole(void) { return 1u; }
static void FET_LED_Update(uint8_t body, uint8_t ext, uint8_t side) { (void)body; (void)ext; (void)side; }

/* FIRMWARE_MODULE */

/* Upper bounds and read grace of the reset/jump wait. Revisions before it have
 * the same blind delays as bare numbers. */
#ifndef RESET_ACK_WAIT_MS
#define RESET_ACK_WAIT_MS 100u
#endif
#ifndef JUMP_ACK_WAIT_MS
#define JUMP_ACK_WAIT_MS 200u
#endif
#ifndef ACK_READ_GRACE_MS
#define ACK_READ_GRACE_MS 50u
#endif
/* A completed IN transfer has only reached the host's driver; a program that
 * polls its port every 10-20 ms needs this long before the device drops off
 * the bus, whatever the firmware's constant says. */
#define HOST_READ_MIN_MS 20u

/* ---- the rest of the firmware, faked --------------------------------------- */
const char VERSION[] = "vTEST";
osThreadId CommandTaskHandle = NULL;
volatile uint8_t touch_scan_flag = 0;
volatile uint8_t debug_flag = 0;
volatile uint8_t debug_stream_mode = SERIAL_DEBUG_STREAM_MODE_FOCUS;
uint8_t debug_channel = 0;
uint8_t player = 1;
uint8_t current_touch_status[34];
packet_capsense_t Touch;
FlashData Flash;
volatile uint8_t benchmark_event_pending = 0;
volatile uint32_t benchmark_event_due_ms = 0;
volatile uint32_t benchmark_event_sequence = 0;
volatile uint8_t benchmark_event_transport = 0;

static input_snapshot_t fake_snapshot;
uint8_t input_snapshot_get_latest(input_snapshot_t *snapshot_out) { *snapshot_out = fake_snapshot; return 1u; }

uint64_t benchmark_cycles64(void) { return (uint64_t)tick * 170000u; }
void benchmark_write_u32_le(uint8_t *dst, uint32_t value) { put_u32le(dst, value); }
void benchmark_write_u64_le(uint8_t *dst, uint64_t value) { put_u64le(dst, value); }
uint32_t benchmark_read_u32_le(const uint8_t *src)
{
	return (uint32_t)src[0] | ((uint32_t)src[1] << 8) | ((uint32_t)src[2] << 16) | ((uint32_t)src[3] << 24);
}
void benchmark_quiet_arm(uint32_t duration_ms) { (void)duration_ms; }
uint8_t benchmark_quiet_active(void) { return 0u; }

uint8_t flash_set_touch_threshold(uint8_t index, uint16_t value) { Flash.touch_threshold[index] = value; return 1u; }
uint8_t flash_touch_sheet_valid(const uint8_t *sheet) { (void)sheet; return 1u; }
uint8_t flash_set_touch_sheet(const uint8_t *sheet) { memcpy(Flash.touch_sheet, sheet, 34u); return 1u; }
uint8_t flash_set_delay_setting(uint8_t index, uint8_t value) { Flash.delay_setting[index] = value; return 1u; }
uint8_t flash_set_controller_role(uint8_t role) { Flash.controller_role = role; return 1u; }

void capsense_uart_stats_get(capsense_uart_stats_t *stats_out) { memset(stats_out, 0, sizeof(*stats_out)); }
void capsense_uart_stats_reset(void) {}
void capsense_debug_stats_get(capsense_debug_stats_t *stats_out) { memset(stats_out, 0, sizeof(*stats_out)); }
void capsense_debug_stats_reset(void) {}
void led_ws2812_recovery_stats_get(led_ws2812_recovery_stats_t *out) { memset(out, 0, sizeof(*out)); }
void button_reclosure_stats_get(button_reclosure_stats_t *out) { memset(out, 0, sizeof(*out)); }
void reset_guard_get_info(reset_guard_info_t *out) { memset(out, 0, sizeof(*out)); }
void reset_guard_prepare_intentional_reset(void) { event(EV_PREPARE); }
void Request_DFU_Mode_And_Reset(void) { event(EV_DFU); reset_tick = tick; longjmp(reset_jmp, EV_DFU); }
void Request_Affine_Bootloader_And_Reset(void) { event(EV_BOOTLOADER); reset_tick = tick; longjmp(reset_jmp, EV_BOOTLOADER); }

static int led_mode_sets;
static uint8_t led_mode_last = 0xFFu;
uint8_t LED_StateLock(void) { return 1u; }
void LED_StateUnlock(void) {}
uint8_t LED_SetMode(uint8_t mode, uint32_t now) { (void)now; led_mode_sets++; led_mode_last = mode; return 1u; }
uint8_t LED_ConfigSet(uint8_t idle_effect, uint8_t idle_brightness, uint16_t host_timeout_ms)
{ (void)idle_effect; (void)idle_brightness; (void)host_timeout_ms; return 1u; }
void LED_StatusSnapshot(LED_Status *status, uint32_t now) { (void)now; memset(status, 0, sizeof(*status)); }
void LED_update_button(uint8_t speed) { (void)speed; }
void LED_update_button_rgb_speed(const uint8_t *rgb_speed, uint8_t count) { (void)rgb_speed; (void)count; }
void LED_update_button_rgb_fade(const uint8_t *rgb_fade, uint8_t count) { (void)rgb_fade; (void)count; }
void LED_SetButtonFrame(const uint8_t rgb[24]) { (void)rgb; }

/* ---- the world ------------------------------------------------------------- */
#define CDC SERIAL_COMMAND_TRANSPORT_CDC
#define HID SERIAL_COMMAND_TRANSPORT_VENDOR_HID
#define HB_PERIOD_MS 100u	/* AFFINE_HEARTBEAT_INTERVAL_MS of the IO DLLs */

static uint32_t hb_period;	/* 0 = no host sends heartbeats */
static uint8_t hb_transport;
static uint32_t hb_last;

static void host_writes(uint8_t transport, const uint8_t *bytes, uint16_t len)
{
	(void)serial_command_feed_isr_transport(bytes, len, (serial_command_transport_t)transport);
}

static uint16_t frame(uint8_t *out, uint8_t cmd, const uint8_t *payload, uint8_t n)
{
	out[0] = 0xFFu;
	out[1] = cmd;
	out[2] = n;
	if (n != 0u) {
		memcpy(&out[3], payload, n);
	}
	out[3u + n] = serial_checksum_sum(out, (uint8_t)(3u + n));
	return (uint16_t)(4u + n);
}

static void host_sends(uint8_t transport, uint8_t cmd, const uint8_t *payload, uint8_t n)
{
	uint8_t buf[64];

	host_writes(transport, buf, frame(buf, cmd, payload, n));
}

static void world_pass(void)
{
	if ((unpoll_ep >= 0) && ((int32_t)(tick - unpoll_until) >= 0)) {
		ep_unpolled[unpoll_ep] = 0;
		unpoll_ep = -1;
	}
	if ((hb_period != 0u) && ((uint32_t)(tick - hb_last) >= hb_period)) {
		host_sends(hb_transport, SERIAL_CMD_HEART_BEAT, NULL, 0u);
		hb_last = tick;
	}
	fake_complete_all();
#ifdef HAVE_CDC_HEARTBEAT
	usb_reporter_service(debug_flag, debug_stream_mode, heart_beat_active(),
			heart_beat_cdc_active(), touch_scan_flag, benchmark_quiet_active());
#else
	usb_reporter_service(debug_flag, debug_stream_mode, heart_beat_active(),
			touch_scan_flag, benchmark_quiet_active());
#endif
	tick++;
}

/* Command_Task's loop body (app_freertos.c). */
static void command_task_pass(void)
{
	serial_frame_t f;

	(void)serial_command_drain_rx_stream();
	while (serial_command_pop(&f)) {
		if ((f.len != 0u) && (f.data[0] == 0xFFu)) {
			if (serial_protocol_frame_valid(f.data, f.len) == 0u) {
				continue;
			}
			serial_commands_process_frame(&f, 0u);
		} else {
			serial_commands_process_legacy_ascii(f.data, f.len);
		}
	}
}

static void run(uint32_t ms)
{
	while (ms-- > 0u) {
		command_task_pass();
		world_pass();
	}
}

/* Command_Task's turn right now; returns what reset the board, if anything. */
static int command_task_until_reset(void)
{
	int kind;

	event_count = 0;
	reset_tick = 0u;
	kind = setjmp(reset_jmp);
	if (kind == 0) {
		command_task_pass();
	}
	return kind;
}

static void heartbeats_start(uint8_t transport)
{
	hb_transport = transport;
	hb_period = HB_PERIOD_MS;
	hb_last = tick - HB_PERIOD_MS;
}

static void world_reset(uint32_t t0)
{
	memset(ep_busy, 0, sizeof(ep_busy));
	memset(ep_unpolled, 0, sizeof(ep_unpolled));
	for (int e = 0; e < EP_COUNT; e++) {
		ep_latency[e] = 1u;
	}
	unpoll_ep = -1;
	cdc_count = vendor_count = custom_sends = 0;
	event_count = 0;
	raw_debug_resets = led_mode_sets = role_sets = 0;
	led_mode_last = 0xFFu;
	hb_period = 0u;
	os_delay_ms = 0u;
	touch_scan_flag = 0u;
	debug_flag = 0u;
	debug_stream_mode = SERIAL_DEBUG_STREAM_MODE_FOCUS;
	memset(&Flash, 0, sizeof(Flash));
	Flash.controller_role = 1u;
	for (int i = 0; i < 14; i++) {
		keyboard_sheet[i] = (uint8_t)(4 + i);
	}
	memset(&fake_snapshot, 0, sizeof(fake_snapshot));
	fake_snapshot.touch_bits[0] = 0x01u;
	fake_snapshot.button_bits[0] = 0x80u;
	hUsbDevice.dev_state = USBD_STATE_CONFIGURED;
	tick = t0;
	/* End the heartbeat holds of the previous world (see cdc_live_stream_test.c). */
	heart_beat_deadline_ms = t0;
	(void)heart_beat_active();
#ifdef HAVE_CDC_HEARTBEAT
	heart_beat_cdc_deadline_ms = t0;
	(void)heart_beat_cdc_active();
#endif
	serial_command_init();
	(void)usb_reporter_init();
	usb_reporter_reset();
	/* The host has been polling for a while: no stale reader evidence. */
	run(10u);
	cdc_count = vendor_count = 0;
}

/* ---- what the hosts read --------------------------------------------------- */
static int frame_ok(const uint8_t *d, uint16_t len, uint8_t cmd)
{
	return (len >= 4u) && (d[0] == 0xFFu) && (d[1] == cmd) && ((uint16_t)(d[2] + 4u) <= len) &&
			(d[3u + d[2]] == serial_checksum_sum(d, (uint8_t)(3u + d[2])));
}

/* A reply on the COM port: exactly one frame per packet, nothing around it. */
static int cdc_reply(int from, uint8_t cmd)
{
	for (int i = from; i < cdc_count; i++) {
		if (frame_ok(cdc_log[i].data, cdc_log[i].len, cmd) &&
				(cdc_log[i].len == (uint16_t)(cdc_log[i].data[2] + 4u))) {
			return i;
		}
	}
	return -1;
}

/* A reply on vendor HID IN: one 64-byte report, the frame, zero padding. */
static int vendor_reply(int from, uint8_t cmd)
{
	for (int i = from; i < vendor_count; i++) {
		const in_packet_t *p = &vendor_log[i];

		if ((p->len == 64u) && frame_ok(p->data, p->len, cmd)) {
			for (uint16_t k = (uint16_t)(p->data[2] + 4u); k < 64u; k++) {
				if (p->data[k] != 0u) {
					return -2;
				}
			}
			return i;
		}
	}
	return -1;
}

static int count_cdc_frames(int from, uint8_t cmd)
{
	int n = 0;

	for (int i = from; i < cdc_count; i++) {
		n += frame_ok(cdc_log[i].data, cdc_log[i].len, cmd);
	}
	return n;
}

/* ---- item 2: replies go back on the transport the command came in on ------ */
typedef struct {
	uint8_t cmd;
	uint8_t n;
	uint8_t payload[4];
} request_t;

/* One of each reply path: the frame builder (sfb_*), serial_reply_emit /
 * serial_send_simple_status, GET_LIVE_STATE's own enqueue and the benchmark
 * echo. */
static const request_t requests[] = {
	{SERIAL_CMD_GET_BOARD_INFO, 0u, {0}},
	{SERIAL_CMD_GET_CONTROLLER_ROLE, 0u, {0}},
	{SERIAL_CMD_READ_MONO_THRESHOLD, 1u, {3u}},
	{SERIAL_CMD_WRITE_MONO_THRESHOLD, 3u, {3u, 0x34u, 0x12u}},
	{SERIAL_CMD_READ_TOUCH_SHEET, 0u, {0}},
	{SERIAL_CMD_READ_DELAY_SETTING, 1u, {1u}},
	{SERIAL_CMD_GET_USB_CDC_STATS, 0u, {0}},
	{SERIAL_CMD_GET_CAPSENSE_UART_STATS, 0u, {0}},
	{SERIAL_CMD_GET_RECOVERY_STATS, 0u, {0}},
	{SERIAL_CMD_GET_LIVE_STATE, 0u, {0}},
	{SERIAL_CMD_LED_MODE, 0u, {0}},
	{SERIAL_CMD_SET_DEBUG_CHANNEL, 1u, {5u}},
	{SERIAL_CMD_BENCHMARK, 4u, {1u, 2u, 3u, 4u}},
};
#define REQUEST_COUNT (sizeof(requests) / sizeof(requests[0]))

/* THE DEFECT. Every reply went to vendor HID IN, so a host that writes its
 * command to the COM port and reads the reply there never got one:
 * boot_test.py --app-jump, the AffineLab C DLL's board-info request, the old C
 * config tool, touch_hid_monitor.py --cdc. The same request over vendor HID
 * still gets its reply there and nowhere else. */
static int case_replies_follow_the_command_transport(void)
{
	for (size_t r = 0u; r < REQUEST_COUNT; r++) {
		const request_t *q = &requests[r];
		int cdc_mark;
		int vendor_mark;

		world_reset(1000u);
		cdc_mark = cdc_count;
		vendor_mark = vendor_count;
		host_sends(CDC, q->cmd, q->payload, q->n);
		run(5u);
		if ((cdc_reply(cdc_mark, q->cmd) < 0) || (cdc_count - cdc_mark != 1) ||
				(vendor_count != vendor_mark)) {
			fprintf(stderr, "cmd 0x%02X over CDC: %d CDC packets, %d vendor reports\n",
					q->cmd, cdc_count - cdc_mark, vendor_count - vendor_mark);
			return 1;
		}

		cdc_mark = cdc_count;
		vendor_mark = vendor_count;
		host_sends(HID, q->cmd, q->payload, q->n);
		run(5u);
		if ((vendor_reply(vendor_mark, q->cmd) < 0) || (vendor_count - vendor_mark != 1) ||
				(cdc_count != cdc_mark)) {
			fprintf(stderr, "cmd 0x%02X over vendor HID: %d CDC packets, %d vendor reports\n",
					q->cmd, cdc_count - cdc_mark, vendor_count - vendor_mark);
			return 1;
		}
	}
	return 0;
}

/* The route is decided per command, not per session: commands from both
 * transports handled in one Command_Task pass each answer on their own. The
 * legacy ASCII echo stays on the COM port right after a vendor HID command. */
static int case_route_is_per_command(void)
{
	static const uint8_t idx = 3u;

	world_reset(1000u);
	host_sends(HID, SERIAL_CMD_GET_CONTROLLER_ROLE, NULL, 0u);
	host_sends(CDC, SERIAL_CMD_READ_MONO_THRESHOLD, &idx, 1u);
	host_sends(HID, SERIAL_CMD_READ_TOUCH_SHEET, NULL, 0u);
	host_writes(CDC, (const uint8_t *)"{LAr2}", 6u);
	host_sends(CDC, SERIAL_CMD_GET_BOARD_INFO, NULL, 0u);
	run(20u);
	CHECK(vendor_count == 2);
	CHECK(vendor_reply(0, SERIAL_CMD_GET_CONTROLLER_ROLE) == 0);
	CHECK(vendor_reply(0, SERIAL_CMD_READ_TOUCH_SHEET) == 1);
	CHECK(cdc_count == 3);
	CHECK(cdc_reply(0, SERIAL_CMD_READ_MONO_THRESHOLD) == 0);
	CHECK((cdc_log[1].len == 6u) && (memcmp(cdc_log[1].data, "(LAr2)", 6u) == 0));
	CHECK(cdc_reply(0, SERIAL_CMD_GET_BOARD_INFO) == 2);
	return 0;
}

/* The AffineLab C IO DLL: it heartbeats on the COM port, reads FF 01 frames
 * there and asks for board info there. The reply lands between two live frames
 * as one whole packet, and the stream keeps its 2 ms rate around it. */
static int case_cdc_reply_shares_the_port_with_the_binary_stream(void)
{
	int mark;
	int at;
	int live = 0;

	world_reset(1000u);
	heartbeats_start(CDC);
	run(100u);
	mark = cdc_count;
	host_sends(CDC, SERIAL_CMD_GET_BOARD_INFO, NULL, 0u);
	run(100u);
	CHECK((at = cdc_reply(mark, SERIAL_CMD_GET_BOARD_INFO)) >= 0);
	CHECK(vendor_count == 0);
	for (int i = mark; i < cdc_count; i++) {
		if (i == at) {
			continue;
		}
		CHECK(frame_ok(cdc_log[i].data, cdc_log[i].len, SERIAL_CMD_AUTO_SCAN));
		CHECK(cdc_log[i].len == 14u);
		live++;
	}
	CHECK((live >= 48) && (live <= 51));
	CHECK(count_cdc_frames(mark, SERIAL_CMD_GET_BOARD_INFO) == 1);
	return 0;
}

/* The Hub (vendor HID) talks to the board while a game reads its ASCII touch
 * stream on the COM port: not one reply byte reaches the port. Unchanged. */
static int case_vendor_replies_never_reach_the_game_port(void)
{
	int mark;

	world_reset(1000u);
	host_writes(CDC, (const uint8_t *)"{STAT}", 6u);
	run(20u);
	mark = cdc_count;
	for (size_t r = 0u; r < REQUEST_COUNT; r++) {
		host_sends(HID, requests[r].cmd, requests[r].payload, requests[r].n);
		run(5u);
	}
	CHECK(vendor_count == (int)REQUEST_COUNT);
	for (int i = mark; i < cdc_count; i++) {
		CHECK((cdc_log[i].len == 9u) && (cdc_log[i].data[0] == 0x28u) && (cdc_log[i].data[8] == 0x29u));
	}
	return 0;
}

/* VOFA+ on the COM port, focus debug stream: FF 09 00 08, then FF 0A 01 ch cs
 * whenever the developer picks another channel. Touch_Task emits one JustFloat
 * frame (6 floats + tail 00 00 80 7F) every millisecond, UsbTx_Task sends one
 * CDC packet per pass. VOFA+ finds its frames by the tail, so the byte stream
 * it reads must be whole frames, with the acks only between two of them. */
#define FOCUS_FLOATS 6u
static const uint8_t vofa_tail[4] = {0x00u, 0x00u, 0x80u, 0x7Fu};

static void touch_task_pass(uint32_t seq)
{
	float values[FOCUS_FLOATS] = {100.0f, 200.0f, 150.0f, -1.0f, 0.0f, 0.0f};

	values[5] = (float)(seq & 0xFFu);
	if ((debug_flag != 0u) && (debug_stream_mode == SERIAL_DEBUG_STREAM_MODE_FOCUS)) {
		(void)serial_capsense_debug_emit_focus(values, FOCUS_FLOATS, vofa_tail, sizeof(vofa_tail));
	}
}

/* THE DEFECT (two of them). The floats and the tail went out as two low-queue
 * packets. At one frame per Touch_Task pass the low queue fills within a few
 * milliseconds, and from then on it took each frame's floats and dropped its
 * tail. And since COM-port commands are answered on the COM port, an ack from
 * the high queue, which is served first, could fall between the two halves. */
static int case_focus_frames_stay_whole_around_com_port_acks(void)
{
	static uint8_t stream[LOG_MAX * 64];
	size_t n = 0u;
	size_t p = 0u;
	int frames = 0;
	int acks = 0;
	int sent = 1;

	world_reset(1000u);
	host_sends(CDC, SERIAL_CMD_TO_DEBUG_MODE, NULL, 0u);
	for (uint32_t ms = 0u; ms < 600u; ms++) {
		/* Two early changes (either half of a two-packet frame at the head
		 * of the queue, before it fills), then one now and then. */
		if ((ms == 4u) || (ms == 5u) || ((ms % 37u) == 36u)) {
			uint8_t channel = (uint8_t)(ms % 34u);

			host_sends(CDC, SERIAL_CMD_SET_DEBUG_CHANNEL, &channel, 1u);
			sent++;
		}
		touch_task_pass(ms);
		command_task_pass();
		world_pass();
	}
	CHECK(debug_flag == 1u);
	CHECK(vendor_count == 0);
	for (int i = 0; i < cdc_count; i++) {
		memcpy(&stream[n], cdc_log[i].data, cdc_log[i].len);
		n += cdc_log[i].len;
	}
	while (p < n) {
		if ((stream[p] == 0xFFu) && (p + 4u <= n) &&
				((stream[p + 1u] == SERIAL_CMD_TO_DEBUG_MODE) ||
				(stream[p + 1u] == SERIAL_CMD_SET_DEBUG_CHANNEL)) &&
				frame_ok(&stream[p], (uint16_t)(n - p), stream[p + 1u])) {
			CHECK(stream[p + 3u + stream[p + 2u] - 1u] == 1u);	/* ok */
			acks++;
			p += stream[p + 2u] + 4u;
			continue;
		}
		if ((p + FOCUS_FLOATS * 4u + 4u > n) ||
				(memcmp(&stream[p + FOCUS_FLOATS * 4u], vofa_tail, 4u) != 0)) {
			fprintf(stderr, "no whole JustFloat frame at byte %u of %u, after %d frames and %d acks:",
					(unsigned)p, (unsigned)n, frames, acks);
			for (size_t k = p; (k < n) && (k < p + 36u); k++) {
				fprintf(stderr, " %02X", stream[k]);
			}
			fprintf(stderr, "\n");
			return 1;
		}
		frames++;
		p += FOCUS_FLOATS * 4u + 4u;
	}
	CHECK(acks == sent);
	CHECK(frames >= 550);
	return 0;
}

/* ---- item 3: reset and jump commands wait for their ack ------------------- */
static int reset_sequence_ok(int kind)
{
	if (kind == EV_RESET) {
		/* __disable_irq(); reset_guard_prepare_intentional_reset(); NVIC_SystemReset(); */
		CHECK(event_count == 3);
		CHECK((events[0] == EV_DISABLE_IRQ) && (events[1] == EV_PREPARE) && (events[2] == EV_RESET));
	} else {
		/* dfu_jump.c announces the reset itself. */
		CHECK(event_count == 1);
		CHECK(events[0] == kind);
	}
	return 0;
}

typedef struct {
	uint8_t cmd;
	uint8_t n;
	uint8_t payload;
	int kind;
	uint32_t limit;
} reset_request_t;

static const reset_request_t resets[] = {
	{SERIAL_CMD_RESET, 0u, 0u, EV_RESET, RESET_ACK_WAIT_MS},
	{SERIAL_CMD_SET_CONTROLLER_ROLE, 1u, 2u, EV_RESET, RESET_ACK_WAIT_MS},
	{SERIAL_CMD_JUMP_TO_DFU, 0u, 0u, EV_DFU, JUMP_ACK_WAIT_MS},
	{SERIAL_CMD_JUMP_TO_BOOTLOADER, 0u, 0u, EV_BOOTLOADER, JUMP_ACK_WAIT_MS},
};
#define RESET_COUNT (sizeof(resets) / sizeof(resets[0]))

/* One reset/jump request on `transport`, handled by Command_Task right away.
 * Returns the ack's packet, NULL if it never reached that transport. */
static const in_packet_t *reset_request(const reset_request_t *q, uint8_t transport,
		uint32_t *t0, int *kind)
{
	int mark = (transport == CDC) ? cdc_count : vendor_count;
	int at;

	host_sends(transport, q->cmd, &q->payload, q->n);
	*t0 = tick;
	*kind = command_task_until_reset();
	at = (transport == CDC) ? cdc_reply(mark, q->cmd) : vendor_reply(mark, q->cmd);
	if (at < 0) {
		return NULL;
	}
	return (transport == CDC) ? &cdc_log[at] : &vendor_log[at];
}

/* THE DEFECT. The ack goes out, then the board resets a fixed 100/200 ms after
 * the request whether the ack has left or not. Now the reset follows the ack's
 * IN completion by the read grace, on either transport, also when the host
 * collects the endpoint late (below the 50 ms in-flight watchdog). */
static int case_reset_follows_the_ack(void)
{
	static const uint32_t late[3] = {0u, 20u, 45u};

	for (size_t r = 0u; r < RESET_COUNT; r++) {
		for (int t = 0; t < 2; t++) {
			for (int l = 0; l < 3; l++) {
				const reset_request_t *q = &resets[r];
				uint8_t transport = (t == 0) ? HID : CDC;
				const in_packet_t *ack;
				uint32_t t0;
				int kind;

				world_reset(1000u);
				if (late[l] != 0u) {
					unpoll_ep = (transport == CDC) ? EP_CDC : EP_VENDOR;
					unpoll_until = tick + late[l];
					ep_unpolled[unpoll_ep] = 1;
				}
				ack = reset_request(q, transport, &t0, &kind);
				if ((ack == NULL) || (kind != q->kind) || (ack->done_tick == 0u) ||
						(reset_tick < ack->done_tick + ACK_READ_GRACE_MS) ||
						(reset_tick > ack->done_tick + ACK_READ_GRACE_MS + 2u)) {
					fprintf(stderr, "cmd 0x%02X on %s, collected %lu ms late: ack %s, "
							"done +%lu, reset +%lu (kind %d)\n", q->cmd,
							(transport == CDC) ? "CDC" : "vendor HID", (unsigned long)late[l],
							(ack == NULL) ? "missing" : "found",
							(unsigned long)((ack != NULL) ? ack->done_tick - t0 : 0u),
							(unsigned long)(reset_tick - t0), kind);
					return 1;
				}
				CHECK(ack->done_tick >= t0 + late[l]);
				/* the host keeps time to read the ack out of its driver */
				CHECK(reset_tick - ack->done_tick >= HOST_READ_MIN_MS);
				CHECK(reset_tick - t0 <= q->limit);
				CHECK(reset_sequence_ok(kind) == 0);
			}
		}
	}
	return 0;
}

/* The host never collects the ack (COM port closed right after the write, as
 * the old C config tool does before its DFU download; a stalled vendor
 * endpoint). The in-flight watchdog flushes it, and the board resets no later
 * than the old blind delay. It never hangs. Also true of the old code. */
static int case_uncollected_ack_still_resets_within_the_old_delay(void)
{
	for (size_t r = 0u; r < RESET_COUNT; r++) {
		for (int t = 0; t < 2; t++) {
			const reset_request_t *q = &resets[r];
			uint8_t transport = (t == 0) ? HID : CDC;
			uint32_t t0;
			int kind;

			world_reset(1000u);
			ep_unpolled[(transport == CDC) ? EP_CDC : EP_VENDOR] = 1;
			(void)reset_request(q, transport, &t0, &kind);
			CHECK(kind == q->kind);
			CHECK(reset_tick - t0 <= q->limit);
			CHECK(reset_sequence_ok(kind) == 0);
		}
	}
	return 0;
}

/* boot_test.py --app-jump next to a CDC IO DLL's binary stream: the ack reaches
 * the COM port and the jump waits for it, not for the live frames around it.
 * The reader takes 2 ms per packet, so a live frame is in flight at the end of
 * every pass: a wait that counted those would run into its limit. */
static int case_bootloader_jump_over_cdc_with_the_stream_running(void)
{
	const in_packet_t *ack;
	uint32_t t0;
	int kind;

	world_reset(1000u);
	ep_latency[EP_CDC] = 2u;
	heartbeats_start(CDC);
	run(50u);
	ack = reset_request(&resets[3], CDC, &t0, &kind);
	CHECK(ack != NULL);
	CHECK((ack->len == 5u) && (memcmp(ack->data, "\xFF\x25\x01\x01\x26", 5u) == 0));
	CHECK(kind == EV_BOOTLOADER);
	CHECK(ack->done_tick != 0u);
	CHECK(reset_tick - ack->done_tick <= ACK_READ_GRACE_MS + 2u);
	CHECK(reset_tick - ack->done_tick >= ACK_READ_GRACE_MS);
	CHECK(reset_tick - ack->done_tick >= HOST_READ_MIN_MS);
	CHECK(vendor_count == 0);
	/* the stream really kept a frame in flight the whole time */
	CHECK(count_cdc_frames(0, SERIAL_CMD_AUTO_SCAN) >= (int)((reset_tick - 1000u) / 2u) - 12);
	return 0;
}

/* ---- item 4: debug mode during a game session ------------------------------ */
static int debug_reply(int transport, int from)
{
	int at = (transport == CDC) ? cdc_reply(from, SERIAL_CMD_TO_DEBUG_MODE) :
			vendor_reply(from, SERIAL_CMD_TO_DEBUG_MODE);

	if (at < 0) {
		return -1;
	}
	return (transport == CDC) ? cdc_log[at].data[3] : vendor_log[at].data[3];
}

/* Enter debug mode the way the Hub does (vendor HID, RAW_34) and return ok. */
static int hub_enters_debug(uint8_t mode)
{
	int mark = vendor_count;

	host_sends(HID, SERIAL_CMD_TO_DEBUG_MODE, &mode, 1u);
	run(3u);
	return debug_reply(HID, mark);
}

static int refused_without_a_trace(void)
{
	int customs = custom_sends;

	CHECK(hub_enters_debug(SERIAL_DEBUG_STREAM_MODE_RAW_34) == 0);
	CHECK(debug_flag == 0u);
	CHECK(debug_stream_mode == SERIAL_DEBUG_STREAM_MODE_FOCUS);
	CHECK((led_mode_sets == 0) && (raw_debug_resets == 0));
	run(20u);
	CHECK(custom_sends >= customs + 18);	/* MI_01 keeps flowing */
	return 0;
}

/* THE DEFECT. An IO DLL heartbeats (the Rust one over vendor HID): TO_DEBUG_MODE
 * RAW_34 stopped the MI_01 report it plays on, and any debug mode forced the
 * LEDs to DIAGNOSTIC. Now refused: ok=0 and nothing changes. */
static int case_debug_refused_during_an_io_dll_session(void)
{
	for (int t = 0; t < 2; t++) {
		world_reset(1000u);
		heartbeats_start((t == 0) ? HID : CDC);
		run(150u);
		CHECK(refused_without_a_trace() == 0);
	}
	return 0;
}

/* THE DEFECT, direct mode: the game opened the COM port, sent {STAT} and reads
 * its ASCII frames. Refused while it reads, and for the reader window after
 * the port goes quiet (the game exits without {HALT}: touch scan stays on). */
static int case_debug_refused_while_a_game_reads_the_port(void)
{
	world_reset(1000u);
	host_writes(CDC, (const uint8_t *)"{STAT}", 6u);
	run(200u);
	CHECK(refused_without_a_trace() == 0);

	ep_unpolled[EP_CDC] = 1;	/* the game closes the port */
	run(100u);
	CHECK(touch_scan_flag == 1u);
	CHECK(refused_without_a_trace() == 0);
	return 0;
}

/* After the game: its heartbeats are gone and nobody has read the COM port for
 * longer than the reader window. The Hub's debug view works again, although
 * touch scan is still on. Also true of the old code. */
static int case_debug_accepted_once_the_game_has_gone(void)
{
	world_reset(1000u);
	heartbeats_start(HID);
	host_writes(CDC, (const uint8_t *)"{STAT}", 6u);
	run(300u);
	hb_period = 0u;
	ep_unpolled[EP_CDC] = 1;
	run(600u);
	CHECK(touch_scan_flag == 1u);
	CHECK(hub_enters_debug(SERIAL_DEBUG_STREAM_MODE_RAW_34) == 1);
	CHECK(debug_flag == 1u);
	CHECK(debug_stream_mode == SERIAL_DEBUG_STREAM_MODE_RAW_34);
	CHECK((led_mode_sets == 1) && (raw_debug_resets == 1));
	return 0;
}

/* A tool that owns the COM port asks there, while it reads a touch stream a
 * game left switched on: a COM port opens exclusively, so no game reads it.
 * Accepted. Also true of the old code (whose reply went to vendor HID). */
static int case_debug_over_the_com_port_is_its_owner_asking(void)
{
	uint8_t mode = SERIAL_DEBUG_STREAM_MODE_FOCUS;
	int mark;

	world_reset(1000u);
	host_writes(CDC, (const uint8_t *)"{STAT}", 6u);
	run(200u);
	mark = cdc_count;
	host_sends(CDC, SERIAL_CMD_TO_DEBUG_MODE, &mode, 1u);
	run(3u);
	CHECK(debug_flag == 1u);
	CHECK((debug_reply(CDC, mark) == 1) || (debug_reply(HID, 0) == 1));
	return 0;
}

static int left_debug_mode_quietly(int vendor_mark, int cdc_mark)
{
	CHECK(debug_flag == 0u);
	CHECK(debug_stream_mode == SERIAL_DEBUG_STREAM_MODE_FOCUS);
	CHECK(raw_debug_resets == 2);		/* entry and exit */
	CHECK((led_mode_sets == 2) && (led_mode_last == LED_MODE_AUTO));
	CHECK(vendor_reply(vendor_mark, SERIAL_CMD_EXIT_DEBUG_MODE) == -1);
	CHECK(cdc_reply(cdc_mark, SERIAL_CMD_EXIT_DEBUG_MODE) == -1);
	return 0;
}

/* THE DEFECT. The Hub left the board in debug mode and a game session starts:
 * a heartbeat ends debug mode with EXIT_DEBUG_MODE's restore and no reply, and
 * MI_01 comes back. */
static int case_heartbeat_ends_debug_mode(void)
{
	int vendor_mark;
	int customs;

	world_reset(1000u);
	CHECK(hub_enters_debug(SERIAL_DEBUG_STREAM_MODE_RAW_34) == 1);
	run(20u);
	customs = custom_sends;
	run(20u);
	CHECK(custom_sends == customs);		/* RAW_34 holds MI_01 */
	vendor_mark = vendor_count;
	heartbeats_start(HID);
	run(3u);
	CHECK(left_debug_mode_quietly(vendor_mark, cdc_count) == 0);
	customs = custom_sends;
	run(20u);
	CHECK(custom_sends >= customs + 18);
	return 0;
}

/* THE DEFECT, direct mode: the game's {RSET}, {HALT} or {STAT} ends debug mode
 * the same way. Its ratio/sensitivity commands do not (only after one of the
 * three can they come). */
static int case_game_start_commands_end_debug_mode(void)
{
	static const char *const starts[3] = {"{RSET}", "{HALT}", "{STAT}"};
	int vendor_mark;
	int cdc_mark;

	for (int i = 0; i < 3; i++) {
		world_reset(1000u);
		CHECK(hub_enters_debug(SERIAL_DEBUG_STREAM_MODE_FOCUS) == 1);
		vendor_mark = vendor_count;
		cdc_mark = cdc_count;
		host_writes(CDC, (const uint8_t *)starts[i], 6u);
		run(3u);
		CHECK(left_debug_mode_quietly(vendor_mark, cdc_mark) == 0);
	}
	world_reset(1000u);
	CHECK(hub_enters_debug(SERIAL_DEBUG_STREAM_MODE_FOCUS) == 1);
	host_writes(CDC, (const uint8_t *)"{LAr2}", 6u);
	run(3u);
	CHECK(debug_flag == 1u);
	return 0;
}

/* EXIT_DEBUG_MODE itself, and a heartbeat outside debug mode, are unchanged:
 * the one restores and replies ok, the other leaves the LED mode alone. */
static int case_exit_debug_mode_and_plain_heartbeats_are_unchanged(void)
{
	int mark;

	world_reset(1000u);
	CHECK(hub_enters_debug(SERIAL_DEBUG_STREAM_MODE_RAW_34) == 1);
	mark = vendor_count;
	host_sends(HID, SERIAL_CMD_EXIT_DEBUG_MODE, NULL, 0u);
	run(3u);
	CHECK(vendor_reply(mark, SERIAL_CMD_EXIT_DEBUG_MODE) >= 0);
	CHECK(vendor_log[vendor_reply(mark, SERIAL_CMD_EXIT_DEBUG_MODE)].data[3] == 1u);
	CHECK(debug_flag == 0u);
	CHECK((led_mode_sets == 2) && (led_mode_last == LED_MODE_AUTO));

	world_reset(1000u);
	heartbeats_start(HID);
	run(500u);
	CHECK((led_mode_sets == 0) && (raw_debug_resets == 0));
	return 0;
}

/* THE DEFECT. The Hub opened its RAW view, then a game session ended debug mode
 * and took the button LEDs under host control; nothing tells the Hub. When its
 * view closes it still sends EXIT_DEBUG_MODE, which forced the LEDs back to
 * the local mode in the middle of the game. Now it gets its ok and nothing
 * changes; the same when debug mode was never on. */
static int case_late_exit_debug_mode_changes_nothing(void)
{
	int mark;
	int at;

	world_reset(1000u);
	mark = vendor_count;
	host_sends(HID, SERIAL_CMD_EXIT_DEBUG_MODE, NULL, 0u);
	run(3u);
	CHECK((at = vendor_reply(mark, SERIAL_CMD_EXIT_DEBUG_MODE)) >= 0);
	CHECK(vendor_log[at].data[3] == 1u);
	CHECK((led_mode_sets == 0) && (raw_debug_resets == 0));

	world_reset(1000u);
	CHECK(hub_enters_debug(SERIAL_DEBUG_STREAM_MODE_RAW_34) == 1);
	heartbeats_start(HID);
	run(150u);
	CHECK(left_debug_mode_quietly(0, 0) == 0);
	mark = vendor_count;
	host_sends(HID, SERIAL_CMD_EXIT_DEBUG_MODE, NULL, 0u);
	run(3u);
	CHECK((at = vendor_reply(mark, SERIAL_CMD_EXIT_DEBUG_MODE)) >= 0);
	CHECK(vendor_log[at].data[3] == 1u);
	CHECK((led_mode_sets == 2) && (raw_debug_resets == 2));
	CHECK(debug_flag == 0u);
	CHECK(debug_stream_mode == SERIAL_DEBUG_STREAM_MODE_FOCUS);
	return 0;
}

int main(int argc, char **argv)
{
	int test = (argc > 1) ? atoi(argv[1]) : -1;

	switch (test) {
	case 0: return case_replies_follow_the_command_transport();
	case 1: return case_route_is_per_command();
	case 2: return case_cdc_reply_shares_the_port_with_the_binary_stream();
	case 3: return case_vendor_replies_never_reach_the_game_port();
	case 4: return case_focus_frames_stay_whole_around_com_port_acks();
	case 10: return case_reset_follows_the_ack();
	case 11: return case_uncollected_ack_still_resets_within_the_old_delay();
	case 12: return case_bootloader_jump_over_cdc_with_the_stream_running();
	case 20: return case_debug_refused_during_an_io_dll_session();
	case 21: return case_debug_refused_while_a_game_reads_the_port();
	case 22: return case_debug_accepted_once_the_game_has_gone();
	case 23: return case_debug_over_the_com_port_is_its_owner_asking();
	case 24: return case_heartbeat_ends_debug_mode();
	case 25: return case_game_start_commands_end_debug_mode();
	case 26: return case_exit_debug_mode_and_plain_heartbeats_are_unchanged();
	case 27: return case_late_exit_debug_mode_changes_nothing();
	default:
		fprintf(stderr, "unknown case %d\n", test);
		return 2;
	}
}
