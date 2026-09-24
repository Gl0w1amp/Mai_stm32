/* Host-native fixture for the play-time touch trace (docs/touch-trace.md).
 *
 * Spliced in below: the real input_snapshot.c, capsense_core.c, usb_reporter.c
 * and the CDC frame builders of serial_reports.c; where the revision has them
 * (TT_HAVE_TRACE) also touch_trace.c and the 0x2D handler of
 * serial_commands.c. The fixture plays the tasks around them, one pass per
 * millisecond: Touch_Task (frames from a scripted PSoC, the stale branch, link
 * resets), Button_Task, Command_Task (replies, echoes, the lease command) and
 * UsbTx_Task, against a fake USB device whose host collects every IN transfer
 * before the next pass unless a case says otherwise.
 *
 * Output lines (tests/test_touch_trace.py reads them):
 *   S pass tick ep elapsed hex   one per accepted IN submit, in submit order;
 *                                ep C cdc, M MI_01, V vendor, K keyboard,
 *                                T MI_05; elapsed = ms since the mode-1 frame
 *                                start (T only)
 *   F seq raw bits sheet thr snap   ground truth per published frame
 *   G seq state                  ground truth state after a checkpointed frame
 *   X name value                 counters at the end
 *   R spans frames checkpoints   the in-fixture replay of the trace
 * Cases that check internal state fail through the exit code. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); return 1; } } while (0)

/* Longer than the 24 bytes CFG_ID carries: the truncation flag is set. */
#ifndef FIXTURE_VERSION
#define FIXTURE_VERSION "v1.7.3-beta.4-12-gabcdef12-dirty"
#endif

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

/* ---- CMSIS / HAL fakes ------------------------------------------------- */
static uint32_t tick;
static volatile uint32_t uwTick;
typedef struct { volatile uint32_t CNT; volatile uint32_t SR; } TIM_TypeDef;
static TIM_TypeDef fake_tim2;
#define TIM2 (&fake_tim2)
#define TIM_SR_UIF 0x01u
typedef struct { volatile uint16_t FNR; } USB_TypeDef;
static USB_TypeDef fake_usb_regs;
#define USB (&fake_usb_regs)
typedef struct { volatile uint32_t VAL; } SysTick_Type;
static SysTick_Type fake_systick;
#define SysTick (&fake_systick)
static uint32_t fake_uid[3] = {0x00380041u, 0x31335111u, 0x20383650u};

static uint32_t HAL_GetTick(void) { return tick; }
static uint32_t HAL_GetUIDw0(void) { return fake_uid[0]; }
static uint32_t HAL_GetUIDw1(void) { return fake_uid[1]; }
static uint32_t HAL_GetUIDw2(void) { return fake_uid[2]; }
static void osDelay(uint32_t ms) { (void)ms; }
static void Board_TouchResetLine_Set(uint8_t level) { (void)level; }

static int cs_depth;
static int fake_faults;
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
}

/* ---- USB device fake --------------------------------------------------- */
#define USBD_OK 0u
#define USBD_BUSY 1u
#define USBD_FAIL 3u
#define USBD_STATE_CONFIGURED 3u
#define TOUCH_HID_REPORT_ID 0x31u

typedef struct { uint8_t dev_state; } USBD_HandleTypeDef;
USBD_HandleTypeDef hUsbDevice;
static uint8_t USBD_GetControllerRole(void) { return 1u; }

enum { EP_CDC, EP_CUSTOM, EP_VENDOR, EP_KEYBOARD, EP_TOUCH, EP_COUNT };
static const char ep_name[EP_COUNT] = { 'C', 'M', 'V', 'K', 'T' };

static struct {
	int busy;
	uint32_t submit_pass;
	int sends;
	int aborts;
	uint8_t data[64];
	uint16_t len;
} ep[EP_COUNT];

static uint32_t pass_no;
static int quiet_output;			/* suppress S lines */
static int touch_busy_once;			/* next touch submit returns BUSY */
static int touch_busy_refusals;
static int guard_owned;

/* Every accepted submit, for the in-fixture decoders. */
typedef struct {
	uint32_t pass;
	uint32_t tick;
	uint8_t ep;
	uint8_t elapsed;
	uint16_t len;
	uint8_t data[64];
} capture_t;
#define CAPTURE_MAX 200000u
static capture_t *captured;
static uint32_t captured_count;

void usb_reporter_notify_cdc_in_complete(uint8_t cdc_ch);
void usb_reporter_notify_custom_hid_in_complete(void);
void usb_reporter_notify_vendor_hid_in_complete(void);
void usb_reporter_notify_keyboard_hid_in_complete(void);
void usb_reporter_notify_touch_hid_in_complete(void);
static uint32_t fixture_touch_elapsed(void);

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

static uint8_t fake_ready(int e)
{
	return (uint8_t)((hUsbDevice.dev_state == USBD_STATE_CONFIGURED) && (ep[e].busy == 0));
}

static uint8_t fake_send(int e, const uint8_t *data, uint16_t len)
{
	uint32_t elapsed = 0u;

	if (cs_depth != 0) {
		fake_faults++;
	}
	if ((hUsbDevice.dev_state != USBD_STATE_CONFIGURED) || (ep[e].busy != 0)) {
		return USBD_BUSY;
	}
	if ((e == EP_TOUCH) && (touch_busy_once != 0)) {
		touch_busy_once = 0;
		touch_busy_refusals++;
		return USBD_BUSY;
	}
	ep[e].busy = 1;
	ep[e].submit_pass = pass_no;
	ep[e].sends++;
	ep[e].len = (len > 64u) ? 64u : len;
	memcpy(ep[e].data, data, ep[e].len);
	if (e == EP_TOUCH) {
		elapsed = fixture_touch_elapsed();
	}
	if (captured_count < CAPTURE_MAX) {
		capture_t *c = &captured[captured_count++];
		c->pass = pass_no;
		c->tick = tick;
		c->ep = (uint8_t)e;
		c->elapsed = (uint8_t)elapsed;
		c->len = ep[e].len;
		memcpy(c->data, data, ep[e].len);
	}
	if (quiet_output == 0) {
		printf("S %u %u %c %u ", (unsigned)pass_no, (unsigned)tick, ep_name[e], (unsigned)elapsed);
		for (uint16_t i = 0u; i < ep[e].len; i++) {
			printf("%02x", data[i]);
		}
		printf("\n");
	}
	return USBD_OK;
}

static uint32_t touch_abort_refused_until;	/* the tx guard is held: aborts fail */

static uint8_t fake_abort(int e)
{
	if ((e == EP_TOUCH) && (tick < touch_abort_refused_until)) {
		return USBD_BUSY;
	}
	ep[e].busy = 0;
	ep[e].aborts++;
	return USBD_OK;
}

static uint8_t UsbTxGuard_Take(uint32_t timeout_ms) { (void)timeout_ms; guard_owned++; return 1u; }
static void UsbTxGuard_Give(void) { guard_owned--; }
static uint8_t CDC_TransmitReady(uint8_t ch) { (void)ch; return fake_ready(EP_CDC); }
static uint8_t CDC_Transmit(uint8_t ch, uint8_t *b, uint16_t n) { (void)ch; return fake_send(EP_CDC, b, n); }
static uint8_t CDC_AbortTx(uint8_t ch) { (void)ch; return fake_abort(EP_CDC); }
static uint8_t mai2_hid_custom_ready(void) { return fake_ready(EP_CUSTOM); }
static uint8_t mai2_hid_custom_send_report(uint8_t *b, uint16_t n) { return fake_send(EP_CUSTOM, b, n); }
static uint8_t mai2_hid_custom_abort(void) { return fake_abort(EP_CUSTOM); }
static uint8_t mai2_hid_vendor_ready(void) { return fake_ready(EP_VENDOR); }
static uint8_t mai2_hid_vendor_send_report(uint8_t *b, uint16_t n) { return fake_send(EP_VENDOR, b, n); }
static uint8_t mai2_hid_vendor_abort(void) { return fake_abort(EP_VENDOR); }
static uint8_t mai2_hid_touch_ready(void) { return fake_ready(EP_TOUCH); }
static uint8_t mai2_hid_touch_send_report(uint8_t *b, uint16_t n) { return fake_send(EP_TOUCH, b, n); }
static uint8_t mai2_hid_touch_abort(void) { return fake_abort(EP_TOUCH); }
static uint8_t USBD_HID_Keyboard_IsReady(USBD_HandleTypeDef *d) { (void)d; return fake_ready(EP_KEYBOARD); }
static uint8_t USBD_HID_Keybaord_SendReport(USBD_HandleTypeDef *d, uint8_t *b, uint16_t n) { (void)d; return fake_send(EP_KEYBOARD, b, n); }
static uint8_t USBD_HID_Keyboard_AbortIn(USBD_HandleTypeDef *d) { (void)d; return fake_abort(EP_KEYBOARD); }

/* ---- what the 0x2D handler must never touch ---------------------------- */
static int forbidden_calls;
void serial_reply_emit(uint8_t command, const uint8_t *payload, uint8_t payload_len)
{
	(void)command; (void)payload; (void)payload_len;
	forbidden_calls++;
}
void serial_send_simple_status(uint8_t command, uint8_t ok) { (void)command; (void)ok; forbidden_calls++; }
void heart_beat_refresh(void) { forbidden_calls++; }
uint8_t LED_StateLock(void) { forbidden_calls++; return 1u; }
void LED_StateUnlock(void) { forbidden_calls++; }
uint8_t LED_SetMode(uint8_t mode, uint32_t now) { (void)mode; (void)now; forbidden_calls++; return 1u; }
void mai2_hid_raw_debug_reset(void) { forbidden_calls++; }
void benchmark_quiet_arm(uint32_t ms) { (void)ms; forbidden_calls++; }

/* FIRMWARE_MODULE */

/* ---- the world around the modules --------------------------------------- */
FlashData Flash;
volatile uint8_t debug_flag;
volatile uint8_t debug_stream_mode;
volatile uint8_t touch_scan_flag;
static uint8_t fake_sim_enabled;
static uint8_t fake_frame_is_sim;
uint8_t capsense_sim_is_enabled(void) { return fake_sim_enabled; }
void capsense_sim_reset(uint32_t now) { (void)now; }
void capsense_uart_stream_reset(void) {}
uint8_t capsense_restart_uart4_rx(void) { return 1u; }
void capsense_request_link_reset(void) {}

#ifdef TT_HAVE_TRACE
volatile uint32_t capsense_last_frame_us;
uint32_t capsense_published_frame_us;
uint32_t capsense_published_isr_count;
uint8_t capsense_published_frame_sim;
/* git_hash: 8 characters, like update_version.ps1's --short=8. */
const FirmwareHeader_t fw_header = {
	.magic = 0x49464641u,
	.version_major = 1u, .version_minor = 7u, .version_patch = 3u,
	.git_hash = "a1b2c3d4",
	.build_timestamp = "2026-09-24 12:00",
	.crc32 = 0x5EEDC0DEu,
};
const char VERSION[] = FIXTURE_VERSION;
#endif

static uint32_t fixture_touch_elapsed(void)
{
	return tick - touch_ep.last_frame_start_tick;
}

/* Service arguments, as UsbTx_Task passes them. */
static uint8_t arg_heartbeat, arg_cdc_heartbeat, arg_bench_quiet;

/* Host model. */
#ifdef TT_HAVE_TRACE
/* SOF-placed passes (usb_sof_sync.c): usbtx_pass tells usb_reporter each pass
 * was placed by the SOF of frame `tick`, as UsbTx_Task does. late_host: the
 * host polls inside the pass, so a report is collected only after the next
 * pass looked, until the passes move (usb_reporter_pass_begin asks). */
static int synced_passes;
static int late_host;
static uint8_t pass_position;
static uint32_t pass_moves;
#endif
static uint32_t touch_stall_until;		/* host does not collect MI_05 before this tick */
static int skip_poll_after_slot3;		/* a trace report armed at elapsed 3 is collected a pass late */
static uint32_t late_touch_pass;		/* ...at this pass */

/* PSoC model: frames every psoc_period ms (0 = silent), each physical channel
 * at 0xB000 plus noise, a touched physical channel 3000 counts higher.
 * psoc_bits12: a 12-bit scan shifted left by 4, as the PSoC sends it.
 * psoc_values: the next frames' values, set by a case. */
static int psoc_bits12;
static const uint16_t *psoc_values;
static uint32_t psoc_period;
static uint32_t psoc_phase;
static uint64_t touched_phys;
static uint32_t noise_state = 0x1234567u;
static uint32_t fixture_frames;
static int print_frames = 1;

static uint32_t noise(void)
{
	noise_state ^= noise_state << 13;
	noise_state ^= noise_state >> 17;
	noise_state ^= noise_state << 5;
	return noise_state;
}

static void psoc_emit(void)
{
	for (uint8_t ch = 0u; ch < CAPSENSE_CHANNEL_COUNT; ch++) {
		uint32_t raw;
		if (psoc_values != NULL) {
			raw = psoc_values[ch];
		} else if (psoc_bits12 != 0) {
			raw = 0xB00u + (noise() & 0x3u);
			if (((touched_phys >> ch) & 1u) != 0u) {
				raw += 187u + (noise() & 0xFu);
			}
			raw <<= 4;
		} else {
			raw = 0xB000u + (noise() & 0x3Fu);
			if (((touched_phys >> ch) & 1u) != 0u) {
				raw += 3000u + (noise() & 0xFFu);
			}
		}
		capsense_rx_touch.channel_raw[ch] = (uint16_t)raw;
	}
	capsense_last_good_frame_tick = tick;
	if (fake_frame_is_sim == 0u) {
		capsense_last_real_frame_tick = tick;
	}
	capsense_frame_counter++;
	if (capsense_protocol_version == 0u) {
		capsense_protocol_version = 1u;
	}
#ifdef TT_HAVE_TRACE
	capsense_last_frame_us = touch_trace_now_us();
#endif
	capsense_data_ready = 1u;
}

static void hex(const uint8_t *p, size_t n)
{
	for (size_t i = 0u; i < n; i++) {
		printf("%02x", p[i]);
	}
}

static void pack_bits(uint8_t *dst)
{
	memset(dst, 0, 5u);
	for (uint8_t i = 0u; i < CAPSENSE_CHANNEL_COUNT; i++) {
		if (capsense_touch_status[i] != 0u) {
			dst[i / 8u] |= (uint8_t)(1u << (i % 8u));
		}
	}
}

/* The checkpoint layout of docs/touch-trace.md, read straight from the
 * algorithm's arrays: independent of capsense_trace_export_state(). */
static void truth_state(uint8_t *out, uint8_t config_epoch)
{
	for (uint8_t i = 0u; i < CAPSENSE_CHANNEL_COUNT; i++) {
		out[2u * i] = (uint8_t)capsense_baseline[i];
		out[2u * i + 1u] = (uint8_t)(capsense_baseline[i] >> 8);
		out[68u + 2u * i] = (uint8_t)capsense_freeze[i];
		out[68u + 2u * i + 1u] = (uint8_t)(capsense_freeze[i] >> 8);
	}
	for (uint8_t h = 0u; h < 16u; h++) {
		uint8_t *r = &out[136u + 9u * h];
		r[0] = capsense_hold_state[h];
		r[1] = capsense_hold_enter_confirm[h];
		r[2] = capsense_hold_release_confirm[h];
		r[3] = capsense_hold_rearm_confirm[h];
		r[4] = capsense_hold_baseline_cooldown[h];
		r[5] = (uint8_t)capsense_hold_duration[h];
		r[6] = (uint8_t)(capsense_hold_duration[h] >> 8);
		r[7] = (uint8_t)capsense_hold_peak_envelope[h];
		r[8] = (uint8_t)(capsense_hold_peak_envelope[h] >> 8);
	}
	pack_bits(&out[280]);
#ifdef TT_HAVE_TRACE
	out[285] = capsense_reset_epoch;
	out[286] = capsense_stale_epoch;
#else
	out[285] = out[286] = 0u;
#endif
	out[287] = config_epoch;
}

static void print_frame_truth(void)
{
	input_snapshot_t snap;
	uint8_t bits[5];

	(void)input_snapshot_get_latest(&snap);
	pack_bits(bits);
	printf("F %u ", (unsigned)fixture_frames);
	hex(Touch.data, 68u);
	printf(" ");
	hex(bits, 5u);
	printf(" ");
	hex(Flash.touch_sheet, 34u);
	printf(" ");
	hex((const uint8_t *)Flash.touch_threshold, 68u);
	printf(" %u\n", (unsigned)snap.seq);
}

/* Touch_Task's pass (app_freertos.c), minus the LED and debug services. */
static void touch_task_pass(void)
{
	if (capsense_data_ready != 0u) {
		memcpy(&Touch, &capsense_rx_touch, sizeof(Touch));
#ifdef TT_HAVE_TRACE
		capsense_published_frame_us = capsense_last_frame_us;
		capsense_published_isr_count = capsense_frame_counter;
		capsense_published_frame_sim = (uint8_t)(capsense_last_good_frame_tick !=
				capsense_last_real_frame_tick);
#endif
		capsense_data_ready = 0u;
		capsense_check();
		capsense_input_snapshot_publish();
		fixture_frames++;
#ifdef TT_HAVE_TRACE
		{
			uint32_t before = tt.ckpt_frame_seq;
			uint8_t state_before = tt.ckpt_state;

			touch_trace_on_frame();
			if ((tt.ckpt_state == 1u) && ((state_before == 0u) || (tt.ckpt_frame_seq != before)) &&
					(tt.ckpt_frame_seq == tt.frame_seq) && (print_frames != 0) &&
					(quiet_output == 0)) {
				uint8_t state[288];

				truth_state(state, tt.config_epoch);
				printf("G %u ", (unsigned)tt.frame_seq);
				hex(state, sizeof(state));
				printf("\n");
			}
		}
#endif
		if ((print_frames != 0) && (quiet_output == 0)) {
			print_frame_truth();
		}
	} else if (capsense_handle_link_stale(HAL_GetTick()) != 0u) {
		capsense_input_snapshot_publish();
#ifdef TT_HAVE_TRACE
		touch_trace_on_nonframe_publish(TOUCH_TRACE_PUB_STALE);
#endif
	}
}

static void link_reset(void)
{
	/* capsense_service_pending_reset(): the only caller, in Touch_Task. */
	capsense_on_boot_button();
}

#ifdef TT_HAVE_TRACE
static void lease(uint8_t transport, uint8_t len, uint8_t op, uint8_t period)
{
	uint8_t frame[8] = {0xFFu, 0x2Du, len, op, period, 0u, 0u, 0u};
	serial_command_context_t ctx;

	frame[3u + len] = (uint8_t)(0xFFu + 0x2Du + len + ((len > 0u) ? op : 0u) +
			((len > 1u) ? period : 0u));
	ctx.data = frame;
	ctx.len = (uint8_t)(len + 4u);
	ctx.transport = transport;
	ctx.dispatch_cycles = 0u;
	handle_serial_cmd_touch_trace(&ctx);
}
#endif

static void host_poll(void)
{
	for (int e = 0; e < EP_COUNT; e++) {
		if ((ep[e].busy == 0) || (ep[e].submit_pass >= pass_no)) {
			continue;
		}
#ifdef TT_HAVE_TRACE
		if ((late_host != 0) && ((ep[e].submit_pass + 1u) >= pass_no)) {
			continue;
		}
#endif
		if (e == EP_TOUCH) {
			if (tick < touch_stall_until) {
				continue;
			}
			if ((late_touch_pass != 0u) && (pass_no < late_touch_pass)) {
				continue;
			}
			late_touch_pass = 0u;
		}
		fake_complete(e);
	}
}

static void usbtx_pass(void)
{
#ifdef TT_HAVE_TRACE
	if ((synced_passes != 0) && (usb_reporter_pass_begin(1u, tick, pass_position) != 0u)) {
		pass_moves++;
		pass_position = (uint8_t)((pass_position + 1u) % 3u);
		late_host = 0;
	}
#endif
	usb_reporter_service(debug_flag, debug_stream_mode, arg_heartbeat,
			arg_cdc_heartbeat, touch_scan_flag, arg_bench_quiet);
	/* A trace report armed at elapsed 3, one skipped host poll and the
	 * unfavourable phase: the next poll lands after the UsbTx pass at
	 * elapsed 5, so that pass still finds the endpoint busy. */
	if ((skip_poll_after_slot3 != 0) && (ep[EP_TOUCH].busy != 0) &&
			(ep[EP_TOUCH].submit_pass == pass_no) && (ep[EP_TOUCH].data[2] == 2u) &&
			(fixture_touch_elapsed() == 3u)) {
		late_touch_pass = pass_no + 3u;
	}
}

static uint8_t button_bits[2];

static void world_reset(uint32_t t0)
{
	memset(ep, 0, sizeof(ep));
	if (captured == NULL) {
		captured = calloc(CAPTURE_MAX, sizeof(capture_t));
	}
	captured_count = 0u;
	tick = t0;
	uwTick = t0;
	pass_no = 1u;
	hUsbDevice.dev_state = USBD_STATE_CONFIGURED;
	memset(&Flash, 0, sizeof(Flash));
	for (uint8_t i = 0u; i < CAPSENSE_CHANNEL_COUNT; i++) {
		Flash.touch_threshold[i] = (uint16_t)(1000u + 10u * i);
		/* A permuted sheet, so logical and physical order differ. */
		Flash.touch_sheet[i] = (uint8_t)((i * 7u + 3u) % CAPSENSE_CHANNEL_COUNT);
	}
	input_snapshot_reset();
	(void)usb_reporter_init();
	usb_reporter_reset();
	capsense_reset_runtime_state();
	psoc_period = 30u;
	psoc_phase = 0u;
	psoc_bits12 = 0;
	psoc_values = NULL;
#ifdef TT_HAVE_TRACE
	synced_passes = 0;
	late_host = 0;
	pass_position = 0u;
	pass_moves = 0u;
#endif
	touched_phys = 0u;
	fixture_frames = 0u;
	debug_flag = 0u;
	debug_stream_mode = 0u;
	touch_scan_flag = 0u;
	arg_heartbeat = arg_cdc_heartbeat = arg_bench_quiet = 0u;
}

/* One millisecond: the host collects, then each task runs once. */
static void run_pass(void (*script)(uint32_t t), uint32_t t0)
{
	host_poll();
	tick++;
	uwTick = tick;
	fake_tim2.CNT = (tick * 7919u) % 1000u;
	fake_systick.VAL = (tick * 104729u) % 170000u;
	fake_usb_regs.FNR = (uint16_t)(0xE000u | (tick & 0x7FFu));
	if (script != NULL) {
		script(tick - t0);
	}
	if ((psoc_period != 0u) && (((tick - t0 + psoc_phase) % psoc_period) == 0u)) {
		psoc_emit();
	}
	touch_task_pass();
	if ((tick % 3u) == 0u) {
		input_snapshot_publish_buttons(button_bits, tick);
	}
	usbtx_pass();
	pass_no++;
}

static void print_counters(void)
{
	usb_touch_hid_stats_t touch;
	usb_reporter_watchdog_stats_t wd;

	usb_reporter_touch_hid_stats_snapshot(&touch);
	usb_reporter_watchdog_stats_get(&wd);
	printf("X stale_drop_count %u\n", (unsigned)touch.stale_drop_count);
	printf("X dropped_frames %u\n", (unsigned)touch.dropped_frames);
	printf("X not_ready_retry_count %u\n", (unsigned)touch.not_ready_retry_count);
	printf("X touch_abort_count %u\n", (unsigned)wd.touch_abort_count);
	printf("X part_send_ok_count %u\n", (unsigned)touch.part_send_ok_count);
	printf("X fake_faults %d\n", fake_faults);
#ifdef TT_HAVE_TRACE
	printf("X trace_abort_total %u\n", (unsigned)touch_trace_usb.trace_abort_total);
	printf("X mode1_deferred_total %u\n", (unsigned)touch_trace_usb.mode1_deferred_total);
	printf("X mode1_stale_after_trace %u\n", (unsigned)touch_trace_usb.mode1_stale_after_trace);
	printf("X frames_suppressed_total %u\n", (unsigned)tt.frames_suppressed_total);
	printf("X ring_drop_total %u\n", (unsigned)tt.ring_drop_total);
	printf("X ckpt_skipped_total %u\n", (unsigned)tt.ckpt_skipped_total);
	printf("X publish_marker_drop %u\n", (unsigned)tt.publish_marker_drop);
	printf("X frame_seq %u\n", (unsigned)tt.frame_seq);
	printf("X boot_id %u\n", (unsigned)tt.boot_id);
	printf("X touch_busy_refusals %d\n", touch_busy_refusals);
#endif
}

/* ---- the scripted 10 s session ------------------------------------------ */
static int lease_holder;	/* the session also holds a trace lease */

static void script_session(uint32_t t)
{
	/* Game-facing path state, per 1-2 s segment. */
	arg_heartbeat = (uint8_t)((t < 4000u) || ((t >= 9000u) && (t < 9500u)));
	arg_cdc_heartbeat = (uint8_t)((t >= 2000u) && (t < 4000u));
	touch_scan_flag = (uint8_t)((t >= 4000u) && (t < 6000u));
	debug_flag = (uint8_t)((t >= 6000u) && (t < 8000u));
	debug_stream_mode = (uint8_t)((t < 7000u) ? SERIAL_DEBUG_STREAM_MODE_RAW_34 :
			SERIAL_DEBUG_STREAM_MODE_FOCUS);
	arg_bench_quiet = (uint8_t)((t >= 8000u) && (t < 8500u));

	/* PSoC: fast scan, a slow-scan stretch, a silent link, fast again. */
	if ((t >= 1000u) && (t < 1600u)) {
		psoc_period = 200u;
	} else if ((t >= 3000u) && (t < 3600u)) {
		psoc_period = 0u;
	} else {
		psoc_period = 30u;
	}
	/* Touches in physical space; one held across the silent link. */
	touched_phys = 0u;
	if (((t / 400u) % 3u) != 0u) {
		touched_phys |= 1ull << ((t / 400u) % 34u);
		touched_phys |= 1ull << ((t / 130u) % 34u);
	}
	if ((t >= 2500u) && (t < 3100u)) {
		touched_phys |= 1ull << Flash.touch_sheet[0];
	}
	if ((t >= 8100u) && (t < 8600u)) {
		touched_phys |= 1ull << Flash.touch_sheet[2];
	}
	button_bits[0] = (uint8_t)(1u << ((t / 150u) % 8u));
	button_bits[1] = (uint8_t)(((t / 700u) % 5u) == 1u ? 0x08u : 0u);

	if ((t % 250u) == 17u) {
		static const uint8_t reply[6] = {0xFFu, 0x1Au, 0x02u, 0x01u, 0xA5u, 0xC3u};
		(void)usb_reporter_vendor_hid_enqueue(reply, sizeof(reply));
	}
	if ((t % 333u) == 5u) {
		static const uint8_t echo[6] = {'(', 'S', 'S', 'T', 'A', ')'};
		(void)usb_reporter_cdc_enqueue_high(echo, sizeof(echo));
	}
	if (t == 5500u) {
		for (int e = 0; e < EP_COUNT; e++) {
			ep[e].busy = 0;		/* the reset flushed the hardware endpoints */
		}
		usb_reporter_notify_bus_reset_from_isr();
	}
	if (t == 7500u) {
		link_reset();
	}
	if (t == 8200u) {
		/* A 0x08 sheet write preempted half way (flash.c loop): swap the
		 * physical channels of two logical pairs, one pair per frame. */
		uint8_t a = Flash.touch_sheet[2];
		Flash.touch_sheet[2] = Flash.touch_sheet[12];
		Flash.touch_sheet[12] = a;
	}
	if (t == 8250u) {
		uint8_t a = Flash.touch_sheet[5];
		Flash.touch_sheet[5] = Flash.touch_sheet[30];
		Flash.touch_sheet[30] = a;
	}
#ifdef TT_HAVE_TRACE
	if (lease_holder != 0) {
		if (t == 100u) {
			lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 2u, 64u);
		} else if ((t > 100u) && ((t % 1000u) == 100u)) {
			lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 1u, 64u);
		}
	}
#endif
}

static void run_session(uint32_t ms)
{
	const uint32_t t0 = 100000u;

	world_reset(t0);
	for (uint32_t i = 0u; i < ms; i++) {
		run_pass(script_session, t0);
	}
	/* Drain. */
	psoc_period = 0u;
	for (uint32_t i = 0u; i < 50u; i++) {
		run_pass(NULL, t0);
	}
}

#ifdef TT_HAVE_TRACE
/* ---- decoding the captured trace, and replaying it ---------------------- */
typedef struct {
	uint32_t seq;
	uint8_t have_a, have_b;
	uint8_t via;		/* kind byte of the FRAME_P that carried it, 0x11 for A + B */
	uint8_t a[64], b[64];
} frame_rec_t;

typedef struct {
	uint32_t seq;
	uint8_t parts;
	uint8_t payload[288];
} ckpt_rec_t;

typedef struct {
	uint32_t seq;
	uint8_t have;
	uint8_t sheet[34];
	uint16_t thr[34];
	uint8_t config_epoch;
} cfg_rec_t;

#define MAX_RECS 8192u
static frame_rec_t *frames;
static uint32_t frame_count;
static ckpt_rec_t *ckpts;
static uint32_t ckpt_count;
static cfg_rec_t *cfgs;
static uint32_t cfg_count;

static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32(uint8_t *p, uint32_t v) { wr16(p, (uint16_t)v); wr16(p + 2, (uint16_t)(v >> 16)); }

/* FRAME_P decoded so far, and the ones whose previous frame record was
 * missing (docs/touch-trace.md "FRAME_P"). */
static uint32_t frame_p_abs, frame_p_delta, frame_p_undecodable;

/* A FRAME_P as the FRAME_A + FRAME_B it stands for, continuing prev (the
 * complete frame record of frame_seq - 1). Fields a FRAME_P does not carry
 * (send_us, publish delay, send_fn) are left 0; game_path is the last one a
 * FRAME_B or STATUS carried. */
static void frame_p_expand(frame_rec_t *f, const frame_rec_t *prev, const uint8_t *r,
		uint8_t game_path)
{
	uint8_t shift = (uint8_t)((r[3] >> 3) & 7u);
	int delta = (r[3] & 0x40u) != 0u;
	uint16_t raw[34];

	for (int k = 0; k < 17; k++) {
		const uint8_t *g = &r[13 + 3 * k];
		uint32_t field[2] = { (uint32_t)g[0] | ((uint32_t)(g[1] & 0x0Fu) << 8),
				((uint32_t)g[1] >> 4) | ((uint32_t)g[2] << 4) };
		for (int j = 0; j < 2; j++) {
			int c = 2 * k + j;
			uint16_t p = (c < 24) ? rd16(&prev->a[16 + 2 * c]) : rd16(&prev->b[16 + 2 * (c - 24)]);
			if (delta) {
				int32_t d = (field[j] >= 2048u) ? (int32_t)field[j] - 4096 : (int32_t)field[j];
				raw[c] = (uint16_t)((int32_t)p + d * (1 << shift));
			} else {
				raw[c] = (uint16_t)(field[j] << shift);
			}
		}
	}
	memset(f->a, 0, 64u);
	f->a[0] = 0x31u; f->a[1] = 1u; f->a[2] = 2u; f->a[3] = 0x10u; f->a[4] = r[4]; f->a[6] = 1u;
	wr32(&f->a[8], f->seq);
	for (int c = 0; c < 24; c++) {
		wr16(&f->a[16 + 2 * c], raw[c]);
	}
	memcpy(f->b, prev->b, 64u);
	f->b[3] = 0x11u;
	f->b[4] = r[4];
	wr32(&f->b[8], f->seq);
	wr32(&f->b[12], 0u);
	for (int c = 24; c < 34; c++) {
		wr16(&f->b[16 + 2 * (c - 24)], raw[c]);
	}
	wr32(&f->b[36], rd32(&prev->b[36]) + rd16(&r[7]));
	memcpy(&f->b[40], &r[9], 4u);
	f->b[44] = (uint8_t)(r[3] & 3u);
	wr16(&f->b[45], 0u);
	f->b[50] = (uint8_t)(prev->b[50] & 0x83u);
	wr16(&f->b[51], (uint16_t)(rd16(&prev->b[51]) + 1u));
	wr32(&f->b[53], rd32(&prev->b[53]) + r[6]);
	f->b[57] = game_path;
	wr16(&f->b[62], 0u);
	f->have_a = f->have_b = 1u;
}

static frame_rec_t *frame_slot(uint32_t seq)
{
	if ((frame_count == 0u) || (frames[frame_count - 1u].seq != seq)) {
		if (frame_count >= MAX_RECS) {
			return NULL;
		}
		memset(&frames[frame_count], 0, sizeof(frames[0]));
		frames[frame_count].seq = seq;
		frame_count++;
	}
	return &frames[frame_count - 1u];
}

/* Decode every mode-2 MI_05 report captured. Reports a watchdog abort or a
 * bus reset took leave incomplete records; those are skipped, as the offline
 * tool must. 0 = every header invariant holds. */
static int decode_trace(void)
{
	uint32_t kept = 0u;
	uint8_t last_game_path = 0u;

	if (frames == NULL) {
		frames = calloc(MAX_RECS, sizeof(frame_rec_t));
		ckpts = calloc(MAX_RECS / 8u, sizeof(ckpt_rec_t));
		cfgs = calloc(MAX_RECS / 8u, sizeof(cfg_rec_t));
	}
	frame_count = ckpt_count = cfg_count = 0u;
	frame_p_abs = frame_p_delta = frame_p_undecodable = 0u;
	for (uint32_t i = 0u; i < captured_count; i++) {
		const uint8_t *r = captured[i].data;
		uint32_t seq;
		uint8_t kind;

		if ((captured[i].ep != EP_TOUCH) || (r[2] != 2u)) {
			continue;
		}
		kind = r[3];
		if ((kind & 0x80u) != 0u) {
			frame_rec_t *prev = (frame_count != 0u) ? &frames[frame_count - 1u] : NULL;
			frame_rec_t *f;

			CHECK((r[0] == 0x31u) && (r[1] == 1u) && (((kind >> 3) & 7u) <= 4u));
			if ((prev == NULL) || (prev->have_a == 0u) || (prev->have_b == 0u) ||
					(r[5] != (uint8_t)(prev->seq + 1u))) {
				frame_p_undecodable++;
				continue;
			}
			f = frame_slot(prev->seq + 1u);
			CHECK(f != NULL);
			prev = &frames[frame_count - 2u];
			frame_p_expand(f, prev, r, last_game_path);
			f->via = kind;
			if ((kind & 0x40u) != 0u) {
				frame_p_delta++;
			} else {
				frame_p_abs++;
			}
			continue;
		}
		CHECK((r[0] == 0x31u) && (r[1] == 1u) && (r[5] == 0u) && (r[6] == 2u) && (r[7] == 0u));
		seq = rd32(&r[8]);
		if (kind == 0x11u) {
			last_game_path = r[57];
		} else if (kind == 0x28u) {
			last_game_path = r[60];
		}
		if ((kind == 0x10u) || (kind == 0x11u)) {
			frame_rec_t *f = frame_slot(seq);
			CHECK(f != NULL);
			if (kind == 0x10u) {
				f->have_a = 1u;
				memcpy(f->a, r, 64u);
			} else {
				f->have_b = 1u;
				f->via = 0x11u;
				memcpy(f->b, r, 64u);
			}
		} else if ((kind >= 0x30u) && (kind <= 0x35u)) {
			ckpt_rec_t *c;
			if ((kind == 0x30u) || (ckpt_count == 0u) || (ckpts[ckpt_count - 1u].seq != seq)) {
				CHECK(ckpt_count < (MAX_RECS / 8u));
				c = &ckpts[ckpt_count++];
				memset(c, 0, sizeof(*c));
				c->seq = seq;
			}
			c = &ckpts[ckpt_count - 1u];
			if (c->parts == (uint8_t)(kind - 0x30u)) {
				memcpy(&c->payload[48u * (kind - 0x30u)], &r[16], 48u);
				c->parts++;
			} else {
				c->parts = 0xFFu;
			}
		} else if ((kind >= 0x20u) && (kind <= 0x24u)) {
			cfg_rec_t *c;
			if (kind == 0x20u) {
				CHECK(cfg_count < (MAX_RECS / 8u));
				c = &cfgs[cfg_count++];
				memset(c, 0, sizeof(*c));
				c->seq = seq;
			}
			if ((cfg_count == 0u) || (cfgs[cfg_count - 1u].seq != seq)) {
				continue;
			}
			c = &cfgs[cfg_count - 1u];
			if (kind == 0x21u) {
				memcpy(c->sheet, &r[16], 34u);
				c->config_epoch = r[50];
				c->have |= 1u;
			} else if (kind == 0x22u) {
				for (int k = 0; k < 24; k++) {
					c->thr[k] = rd16(&r[16 + 2 * k]);
				}
				c->have |= 2u;
			} else if (kind == 0x23u) {
				for (int k = 0; k < 10; k++) {
					c->thr[24 + k] = rd16(&r[16 + 2 * k]);
				}
				CHECK(((c->have & 1u) == 0u) || (r[36] == c->config_epoch));
				c->have |= 4u;
			} else if (kind == 0x24u) {
				c->have |= 8u;
			}
		}
	}
	/* Drop the incomplete records. */
	for (uint32_t i = 0u; i < frame_count; i++) {
		if ((frames[i].have_a != 0u) && (frames[i].have_b != 0u)) {
			frames[kept++] = frames[i];
		}
	}
	frame_count = kept;
	kept = 0u;
	for (uint32_t i = 0u; i < ckpt_count; i++) {
		if (ckpts[i].parts == 6u) {
			ckpts[kept++] = ckpts[i];
		}
	}
	ckpt_count = kept;
	kept = 0u;
	for (uint32_t i = 0u; i < cfg_count; i++) {
		if (cfgs[i].have == 0x0Fu) {
			cfgs[kept++] = cfgs[i];
		}
	}
	cfg_count = kept;
	return 0;
}

static const ckpt_rec_t *ckpt_at(uint32_t seq)
{
	for (uint32_t i = 0u; i < ckpt_count; i++) {
		if (ckpts[i].seq == seq) {
			return &ckpts[i];
		}
	}
	return NULL;
}

static const frame_rec_t *frame_at(uint32_t seq)
{
	for (uint32_t i = 0u; i < frame_count; i++) {
		if (frames[i].seq == seq) {
			return &frames[i];
		}
	}
	return NULL;
}

/* The config a checkpoint was taken under: the latest CFG set at or before
 * it with its config_epoch. */
static const cfg_rec_t *cfg_for(uint32_t seq, uint8_t config_epoch)
{
	const cfg_rec_t *best = NULL;

	for (uint32_t i = 0u; i < cfg_count; i++) {
		if ((cfgs[i].seq <= seq) && (cfgs[i].config_epoch == config_epoch)) {
			best = &cfgs[i];
		}
	}
	return best;
}

/* Everything capsense_check() could read, set to junk: a replay only works if
 * the checkpoint restores all of it. */
static void scramble_state(void)
{
	for (uint8_t i = 0u; i < CAPSENSE_CHANNEL_COUNT; i++) {
		capsense_baseline[i] = (uint16_t)(0x5A5Au + i);
		/* Above any raw value: a hold left on a junk freeze releases. */
		capsense_freeze[i] = (uint16_t)(0xFFF0u - i);
		capsense_touch_status[i] = (uint8_t)(i & 1u);
	}
	for (uint8_t h = 0u; h < 16u; h++) {
		capsense_hold_state[h] = (uint8_t)(h % 3u);
		capsense_hold_enter_confirm[h] = 0x77u;
		capsense_hold_release_confirm[h] = 0x66u;
		capsense_hold_rearm_confirm[h] = 0x55u;
		capsense_hold_baseline_cooldown[h] = 0x44u;
		capsense_hold_duration[h] = 0x3333u;
		capsense_hold_peak_envelope[h] = 0x2222u;
		capsense_hold_prev_raw[h] = 0x1111u;
		capsense_hold_release_level[h] = 0x0999u;
	}
}

static void import_state(const uint8_t *p)
{
	for (uint8_t i = 0u; i < CAPSENSE_CHANNEL_COUNT; i++) {
		capsense_baseline[i] = rd16(&p[2u * i]);
		capsense_freeze[i] = rd16(&p[68u + 2u * i]);
		capsense_touch_status[i] = (uint8_t)((p[280u + i / 8u] >> (i % 8u)) & 1u);
	}
	for (uint8_t h = 0u; h < 16u; h++) {
		const uint8_t *r = &p[136u + 9u * h];
		capsense_hold_state[h] = r[0];
		capsense_hold_enter_confirm[h] = r[1];
		capsense_hold_release_confirm[h] = r[2];
		capsense_hold_rearm_confirm[h] = r[3];
		capsense_hold_baseline_cooldown[h] = r[4];
		capsense_hold_duration[h] = rd16(&r[5]);
		capsense_hold_peak_envelope[h] = rd16(&r[7]);
	}
	capsense_reset_epoch = p[285];
	capsense_stale_epoch = p[286];
}

/* From every checkpoint whose config is recorded, run the recorded raw frames
 * through the real capsense_check() and require every touch bit and every
 * later checkpoint of the span to match byte for byte. */
static int replay_trace(uint32_t *spans_out, uint32_t *frames_out, uint32_t *ckpt_matches_out)
{
	uint32_t spans = 0u, replayed = 0u, matches = 0u, uncovered = 0u;
	static uint8_t covered[MAX_RECS];
	FlashData saved_flash = Flash;
	packet_capsense_t saved_touch = Touch;

	CHECK(decode_trace() == 0);
	memset(covered, 0, sizeof(covered));
	for (uint32_t c = 0u; c < ckpt_count; c++) {
		const ckpt_rec_t *start = &ckpts[c];
		const cfg_rec_t *cfg = cfg_for(start->seq, start->payload[287]);
		uint8_t reset_epoch = start->payload[285];
		uint8_t stale_epoch = start->payload[286];
		uint8_t config_epoch = start->payload[287];

		if (cfg == NULL) {
			continue;
		}
		scramble_state();
		import_state(start->payload);
		memcpy(Flash.touch_sheet, cfg->sheet, 34u);
		memcpy(Flash.touch_threshold, cfg->thr, sizeof(cfg->thr));
		spans++;
		if (start->seq < MAX_RECS) {
			covered[start->seq] = 1u;	/* its outcome is the checkpoint */
		}
		for (uint32_t seq = start->seq + 1u; ; seq++) {
			const frame_rec_t *f = frame_at(seq);
			const ckpt_rec_t *later;
			uint8_t bits[5];
			uint8_t flags;

			if (f == NULL) {
				break;
			}
			flags = f->b[50];
			if ((flags & 0x60u) != 0u) {	/* SYNC or RECORDS_LOST: a new span */
				break;
			}
			CHECK(f->b[49] == config_epoch);
			if (f->b[47] != reset_epoch) {
				capsense_reset_runtime_state();
			} else if (f->b[48] != stale_epoch) {
				uint32_t saved_good = capsense_last_good_frame_tick;
				capsense_last_good_frame_tick = tick - CAPSENSE_LINK_STALE_RELEASE_MS;
				(void)capsense_handle_link_stale(tick);
				capsense_last_good_frame_tick = saved_good;
			}
			CHECK((f->b[47] == capsense_reset_epoch) && (f->b[48] == capsense_stale_epoch));
			reset_epoch = f->b[47];
			stale_epoch = f->b[48];
			memcpy(&Touch.data[0], &f->a[16], 48u);
			memcpy(&Touch.data[48], &f->b[16], 20u);
			capsense_check();
			pack_bits(bits);
			if (memcmp(bits, &f->b[40], 5u) != 0) {
				fprintf(stderr, "replay: bits differ at frame %u (span from %u)\n",
						(unsigned)seq, (unsigned)start->seq);
				return 1;
			}
			replayed++;
			if (seq < MAX_RECS) {
				covered[seq] = 1u;
			}
			later = ckpt_at(seq);
			if (later != NULL) {
				uint8_t state[288];
				capsense_trace_export_state(state);
				state[287] = config_epoch;
				if (memcmp(state, later->payload, 288u) != 0) {
					for (int k = 0; k < 288; k++) {
						if (state[k] != later->payload[k]) {
							fprintf(stderr, "replay: checkpoint %u byte %d: %02x != %02x\n",
									(unsigned)seq, k, state[k], later->payload[k]);
							break;
						}
					}
					return 1;
				}
				matches++;
			}
		}
	}
	Flash = saved_flash;
	Touch = saved_touch;
	/* Every recorded frame is replayable: a sync frame, or reached from one. */
	for (uint32_t i = 0u; i < frame_count; i++) {
		if ((frames[i].seq >= MAX_RECS) || (covered[frames[i].seq] == 0u)) {
			uncovered++;
			fprintf(stderr, "replay: frame %u is in no replayable span\n", (unsigned)frames[i].seq);
		}
	}
	*spans_out = spans;
	*frames_out = replayed;
	*ckpt_matches_out = matches;
	printf("R %u %u %u %u %u\n", (unsigned)spans, (unsigned)replayed, (unsigned)matches,
			(unsigned)frame_count, (unsigned)uncovered);
	printf("X frame_p %u %u %u\n", (unsigned)frame_p_abs, (unsigned)frame_p_delta,
			(unsigned)frame_p_undecodable);
	CHECK(uncovered == 0u);
	return 0;
}

static int invariants_ok(void)
{
	return (fake_faults == 0) && (cs_depth == 0) && (guard_owned == 0);
}
#endif

/* ---- cases -------------------------------------------------------------- */

/* No lease: the reference output of every endpoint. */
static int case_session_no_lease(void)
{
	lease_holder = 0;
	run_session(10000u);
	print_counters();
	return 0;
}

#ifdef TT_HAVE_TRACE
/* The same session with a lease held throughout, replayed afterwards. */
static int case_session_lease(void)
{
	uint32_t spans, replayed, matches;

	lease_holder = 1;
	run_session(10000u);
	print_counters();
	CHECK(invariants_ok());
	CHECK(replay_trace(&spans, &replayed, &matches) == 0);
	CHECK((spans >= 3u) && (replayed >= 200u) && (matches >= 3u));
	return 0;
}

/* One skipped host poll after each report armed at slot 3. */
static int case_session_slot3_skip(void)
{
	lease_holder = 1;
	skip_poll_after_slot3 = 1;
	run_session(10000u);
	print_counters();
	CHECK(invariants_ok());
	return 0;
}

static void script_steady(uint32_t t)
{
	(void)t;
	arg_heartbeat = 1u;
	touched_phys = (((t / 90u) % 2u) != 0u) ? (1ull << Flash.touch_sheet[3]) : 0u;
	if ((t % 1000u) == 10u) {
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, (t == 10u) ? 2u : 1u, 16u);
	}
}

/* The host stops collecting MI_05 right after a trace report went out: the
 * 50 ms in-flight watchdog aborts it. */
static int case_watchdog_abort_of_a_trace_report(void)
{
	const uint32_t t0 = 5000u;
	usb_touch_hid_stats_t before, after;
	usb_reporter_watchdog_stats_t wd;
	uint32_t abort_pass = 0u;
	int pending_at_abort = 0;

	quiet_output = 1;
	world_reset(t0);
	psoc_period = 10u;
	for (uint32_t i = 0u; i < 400u; i++) {
		run_pass(script_steady, t0);
	}
	/* Run until a trace report is in flight, then stall the host. */
	for (uint32_t i = 0u; i < 200u; i++) {
		run_pass(script_steady, t0);
		if ((ep[EP_TOUCH].busy != 0) && (ep[EP_TOUCH].data[2] == 2u)) {
			break;
		}
	}
	CHECK((ep[EP_TOUCH].busy != 0) && (ep[EP_TOUCH].data[2] == 2u));
	CHECK(touch_inflight_is_trace == 1u);
	usb_reporter_touch_hid_stats_snapshot(&before);
	touch_stall_until = tick + 1000u;
	for (uint32_t i = 0u; i < 70u; i++) {
		int aborts = ep[EP_TOUCH].aborts;
		uint8_t pending = touch_ep.frame_pending;
		uint8_t part = touch_ep.part_index;
		run_pass(script_steady, t0);
		if (ep[EP_TOUCH].aborts != aborts) {
			abort_pass = pass_no - 1u;
			/* A mode-1 frame pending at the abort was never submitted (part 0)
			 * and goes out in the same pass instead of being dropped. */
			pending_at_abort = pending;
			CHECK((pending == 0u) || (part == 0u));
			if (pending != 0u) {
				CHECK((ep[EP_TOUCH].busy != 0) && (ep[EP_TOUCH].data[2] == 1u) &&
						(ep[EP_TOUCH].submit_pass == abort_pass));
			}
			break;
		}
	}
	CHECK(abort_pass != 0u);
	usb_reporter_touch_hid_stats_snapshot(&after);
	usb_reporter_watchdog_stats_get(&wd);
	if (touch_trace_usb.mode1_stale_after_trace != (after.stale_drop_count - before.stale_drop_count)) {
		fprintf(stderr, "stale %u->%u dropped %u->%u after_trace %u trace_abort %u wd %u\n",
				(unsigned)before.stale_drop_count, (unsigned)after.stale_drop_count,
				(unsigned)before.dropped_frames, (unsigned)after.dropped_frames,
				(unsigned)touch_trace_usb.mode1_stale_after_trace,
				(unsigned)touch_trace_usb.trace_abort_total, (unsigned)wd.touch_abort_count);
	}
	CHECK(touch_trace_usb.trace_abort_total == 1u);
	CHECK(wd.touch_abort_count == 0u);
	/* Only the 15 ms stale rule dropped mode-1 frames, and each of those is
	 * attributed to the stuck trace report. */
	CHECK(after.stale_drop_count > before.stale_drop_count);
	CHECK((after.dropped_frames - before.dropped_frames) ==
			(after.stale_drop_count - before.stale_drop_count));
	CHECK(touch_trace_usb.mode1_stale_after_trace ==
			(after.stale_drop_count - before.stale_drop_count));
	CHECK(touch_inflight_is_trace == 0u);
	(void)pending_at_abort;
	/* Traffic resumes. */
	touch_stall_until = 0u;
	for (uint32_t i = 0u; i < 200u; i++) {
		run_pass(script_steady, t0);
	}
	CHECK(ep[EP_TOUCH].aborts == 1);
	CHECK(invariants_ok());
	return 0;
}

/* A bus reset takes a trace report in flight. */
static int case_bus_reset_with_a_trace_report_in_flight(void)
{
	const uint32_t t0 = 5000u;
	usb_touch_hid_stats_t before, after;

	quiet_output = 1;
	world_reset(t0);
	psoc_period = 10u;
	for (uint32_t i = 0u; i < 400u; i++) {
		run_pass(script_steady, t0);
	}
	for (uint32_t i = 0u; i < 200u; i++) {
		run_pass(script_steady, t0);
		if ((ep[EP_TOUCH].busy != 0) && (ep[EP_TOUCH].data[2] == 2u) &&
				(touch_ep.frame_pending == 0u)) {
			break;
		}
	}
	CHECK((ep[EP_TOUCH].busy != 0) && (ep[EP_TOUCH].data[2] == 2u));
	CHECK(touch_ep.frame_pending == 0u);
	usb_reporter_touch_hid_stats_snapshot(&before);
	for (int e = 0; e < EP_COUNT; e++) {
		ep[e].busy = 0;
	}
	usb_reporter_notify_bus_reset_from_isr();
	run_pass(script_steady, t0);
	usb_reporter_touch_hid_stats_snapshot(&after);
	CHECK(after.dropped_frames == before.dropped_frames);
	CHECK(touch_trace_usb.trace_abort_total == 1u);
	CHECK(touch_inflight_is_trace == 0u || ep[EP_TOUCH].data[2] == 2u);
	CHECK(invariants_ok());
	return 0;
}

/* 0x2D: transport, length, ops, expiry, stop, the period rule and what the
 * command leaves alone. */
static int case_lease_semantics(void)
{
	const uint32_t t0 = 20000u;
	uint8_t epoch;
	uint32_t primask;
	uint8_t period;

	quiet_output = 1;
	world_reset(t0);
	debug_flag = 1u;
	debug_stream_mode = 1u;
	touch_scan_flag = 1u;

	/* CDC can never start it; nor can a short payload or an unknown op. */
	lease(SERIAL_COMMAND_TRANSPORT_CDC, 2u, 1u, 64u);
	CHECK(tt.lease_armed == 0u);
	lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 1u, 1u, 0u);
	CHECK(tt.lease_armed == 0u);
	lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 0u, 0u, 0u);
	CHECK(tt.lease_armed == 0u);
	lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 3u, 64u);
	CHECK(tt.lease_armed == 0u);
	CHECK(tt.boot_id == 0u);

	/* op=1 starts: new epoch, lease-start sync, STATUS due. */
	lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 1u, 64u);
	CHECK((tt.lease_armed == 1u) && (tt.lease_epoch == 1u));
	CHECK(tt.sync_request == TOUCH_TRACE_SYNC_LEASE_START);
	CHECK(tt.status_due == 1u);
	CHECK(tt.boot_id != 0u);
	tt.sync_request = 0u;
	tt.status_due = 0u;
	/* op=1 again refreshes only; op=2 adds a resync but no new epoch. */
	lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 1u, 64u);
	CHECK((tt.lease_epoch == 1u) && (tt.sync_request == 0u) && (tt.status_due == 0u));
	lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 2u, 64u);
	CHECK((tt.lease_epoch == 1u) && (tt.sync_request == TOUCH_TRACE_SYNC_RESYNC) &&
			(tt.status_due == 1u));

	/* Nothing a game depends on moved, nothing was replied or queued. */
	CHECK(forbidden_calls == 0);
	CHECK((debug_flag == 1u) && (debug_stream_mode == 1u) && (touch_scan_flag == 1u));
	CHECK(uxQueueMessagesWaiting(vendor_hid_queue) == 0u);
	CHECK((uxQueueMessagesWaiting(cdc_high_queue) == 0u) && (uxQueueMessagesWaiting(cdc_low_queue) == 0u));

	/* Expiry: live for 2999 ms after the last refresh, gone at 3000. */
	tick += 2999u;
	CHECK(tt_lease_live(tick) == 1u);
	tick += 1u;
	CHECK(tt_lease_live(tick) == 0u);
	CHECK((tt.lease_armed == 0u) && (tt.sync_request == 0u) && (tt.status_due == 0u));
	/* A refresh after expiry is a new lease. */
	lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 1u, 64u);
	CHECK((tt.lease_armed == 1u) && (tt.lease_epoch == 2u));
	CHECK(tt.sync_request == TOUCH_TRACE_SYNC_LEASE_START);
	/* Stop. */
	lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 0u, 0u);
	CHECK((tt.lease_armed == 0u) && (tt.sync_request == 0u));
	/* An expired-but-unobserved lease is not "refreshed" by a late op=1. */
	lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 1u, 64u);
	epoch = tt.lease_epoch;
	tick += 5000u;
	lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 1u, 64u);
	CHECK(tt.lease_epoch == (uint8_t)(epoch + 1u));
	CHECK((tt.sync_request & TOUCH_TRACE_SYNC_LEASE_START) != 0u);

	/* Two holders: (64, 0) -> 64; (64, 32) -> 32; values below 16 -> 16. */
	for (int i = 0; i < 10; i++) {
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 1u, 64u);
		tick += 500u;
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 1u, 0u);
		tick += 500u;
		primask = critical_section_enter();
		period = tt_period_locked(tick);
		critical_section_exit(primask);
		CHECK(period == 64u);
	}
	for (int i = 0; i < 10; i++) {
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 1u, 64u);
		tick += 500u;
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 1u, 32u);
		tick += 500u;
		primask = critical_section_enter();
		period = tt_period_locked(tick);
		critical_section_exit(primask);
		CHECK(period == 32u);
	}
	/* The 32 holder leaves: 64 takes over within one refresh after 3 s. */
	for (int i = 0; i < 5; i++) {
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 1u, 64u);
		tick += 1000u;
	}
	primask = critical_section_enter();
	period = tt_period_locked(tick);
	critical_section_exit(primask);
	CHECK(period == 64u);
	/* Only a "no preference" holder: sync points only. */
	for (int i = 0; i < 5; i++) {
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 1u, 0u);
		tick += 1000u;
	}
	primask = critical_section_enter();
	period = tt_period_locked(tick);
	critical_section_exit(primask);
	CHECK(period == 0u);
	lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 1u, 3u);
	primask = critical_section_enter();
	period = tt_period_locked(tick);
	critical_section_exit(primask);
	CHECK(period == 16u);

	CHECK(forbidden_calls == 0);
	CHECK(uxQueueMessagesWaiting(vendor_hid_queue) == 0u);
	CHECK(invariants_ok());
	return 0;
}

/* Set by script_overload when its two loss scenarios really happened. */
static int overload_config_during_loss;
static int overload_rearm_during_loss;

/* PSoC at 500 fps against the 400 trace slots per second of the millisecond
 * pass clock (with one-report frames, 300 fps would fit). */
static void script_overload(uint32_t t)
{
	/* As Touch_Task left it: a loss waiting for its resumption. */
	const int loss_pending = (tt.sync_pending == TOUCH_TRACE_SYNC_LOSS);

	arg_heartbeat = 1u;
	touched_phys = 0u;
	if (((t / 60u) % 3u) != 0u) {
		touched_phys |= 1ull << Flash.touch_sheet[(t / 60u) % 34u];
	}
	if ((t / 500u) % 2u) {
		touched_phys |= 1ull << Flash.touch_sheet[20];
	}
	/* No refresh at 2010 and 3010: the lease lapses at 4010, and the refresh
	 * of that very pass re-arms it before Touch_Task has seen it dead. The
	 * host stall from 3980 keeps a loss of the old lease pending across it. */
	if (t == 4010u) {
		overload_rearm_during_loss = loss_pending && (tt.lease_armed != 0u) &&
				((int32_t)(tt.lease_deadline_ms - tick) <= 0);
	}
	if (((t % 1000u) == 10u) && (t != 2010u) && (t != 3010u)) {
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, (t == 10u) ? 2u : 1u, 16u);
	}
	if (t == 2500u) {
		Flash.touch_threshold[7] = 1500u;	/* a config change under overload */
	}
	/* A config write that lands while a loss waits for its resumption. */
	if ((t >= 3000u) && (t < 3900u) && (overload_config_during_loss == 0) && loss_pending) {
		Flash.touch_threshold[9] = 1400u;
		overload_config_during_loss = 1;
	}
	if (t == 3980u) {
		touch_stall_until = tick + 40u;	/* under the 50 ms watchdog */
	}
}

/* Frames per second of the overload case; a second argument overrides the
 * 300 (for measuring the trace yield at other rates by hand). */
static uint32_t overload_fps = 500u;

static int case_overload(void)
{
	const uint32_t t0 = 30000u;
	uint32_t spans, replayed, matches;

	world_reset(t0);
	psoc_period = 0u;
	for (uint32_t i = 0u; i < 5000u; i++) {
		/* 500 fps: a frame every 2 ms. */
		if (((i * overload_fps) / 1000u) != (((i + 1u) * overload_fps) / 1000u)) {
			psoc_emit();
		}
		run_pass(script_overload, t0);
	}
	psoc_period = 0u;
	for (uint32_t i = 0u; i < 100u; i++) {
		run_pass(NULL, t0);
	}
	print_counters();
	printf("X overload_config_during_loss %d\n", overload_config_during_loss);
	printf("X overload_rearm_during_loss %d\n", overload_rearm_during_loss);
	CHECK(invariants_ok());
	CHECK(tt.frames_suppressed_total > 0u);
	/* At the default rate a loss is pending at both moments; at a rate given
	 * by hand the ring may keep up, and there is no loss to wait on. */
	CHECK((overload_fps != 500u) || (overload_config_during_loss && overload_rearm_during_loss));
	CHECK(replay_trace(&spans, &replayed, &matches) == 0);
	CHECK((spans >= 10u) && (replayed >= 300u));
	return 0;
}

/* A refused submit keeps its trace_seq: no false gap. */
static int case_busy_retry_keeps_trace_seq(void)
{
	const uint32_t t0 = 40000u;

	world_reset(t0);
	psoc_period = 30u;
	for (uint32_t i = 0u; i < 3000u; i++) {
		if ((i % 97u) == 50u) {
			touch_busy_once = 1;
		}
		run_pass(script_steady, t0);
	}
	print_counters();
	CHECK(touch_busy_refusals > 20);
	CHECK(invariants_ok());
	return 0;
}

/* Touch publishes without a frame. */
static void script_publish(uint32_t t)
{
	arg_heartbeat = 1u;
	/* Silent link twice: first with nothing held, then with a hold. */
	if (((t >= 1000u) && (t < 1600u)) || ((t >= 2500u) && (t < 3100u))) {
		psoc_period = 0u;
	} else {
		psoc_period = 30u;
	}
	touched_phys = ((t >= 2000u) && (t < 2600u)) ? (1ull << Flash.touch_sheet[1]) : 0u;
	if (t == 4000u) {
		link_reset();
	}
	if ((t % 1000u) == 10u) {
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, (t == 10u) ? 2u : 1u, 64u);
	}
	/* A host that stops collecting MI_05 while the link goes silent again:
	 * the ring fills, the marker is dropped and counted. */
	if (t == 5000u) {
		touch_stall_until = tick + 900u;
		touch_abort_refused_until = tick + 900u;
	}
	/* A touch on every other frame: deltas no FRAME_P encodes, so each
	 * frame takes two reports and the last slot fills too. */
	if ((t >= 5000u) && (t < 5300u)) {
		touched_phys = (((t / 30u) & 1u) != 0u) ? (1ull << Flash.touch_sheet[5]) : 0u;
	}
	if ((t >= 5300u) && (t < 5800u)) {
		psoc_period = 0u;
	}
}

static int case_publish_records(void)
{
	const uint32_t t0 = 60000u;

	world_reset(t0);
	for (uint32_t i = 0u; i < 7000u; i++) {
		run_pass(script_publish, t0);
	}
	print_counters();
	CHECK(tt.publish_marker_drop >= 1u);
	CHECK(invariants_ok());
	return 0;
}

/* boot_id: stable within a boot, different on the next boot. */
static int case_boot_id(void)
{
	const uint32_t t0 = 70000u;
	uint32_t first;

	quiet_output = 1;
	world_reset(t0);
	for (uint32_t i = 0u; i < 1500u; i++) {
		run_pass(script_steady, t0);
	}
	first = tt.boot_id;
	CHECK(first != 0u);
	for (uint32_t i = 0u; i < 1500u; i++) {
		run_pass(script_steady, t0);
	}
	CHECK(tt.boot_id == first);
	/* Reboot: all RAM state gone, same board, the first lease comes at
	 * another moment. */
	memset(&tt, 0, sizeof(tt));
	world_reset(t0 + 12345u);
	for (uint32_t i = 0u; i < 1500u; i++) {
		run_pass(script_steady, t0 + 12345u);
	}
	CHECK((tt.boot_id != 0u) && (tt.boot_id != first));
	printf("X boot_ids %u %u\n", (unsigned)first, (unsigned)tt.boot_id);
	return 0;
}

/* send_fn keeps FN, LSOF and LCK and masks the D+/D- line state. */
static int case_send_fn(void)
{
	const uint32_t t0 = 80000u;
	uint32_t checked = 0u;

	quiet_output = 1;
	world_reset(t0);
	for (uint32_t i = 0u; i < 2000u; i++) {
		run_pass(script_steady, t0);
	}
	for (uint32_t i = 0u; i < captured_count; i++) {
		const capture_t *c = &captured[i];
		if ((c->ep == EP_TOUCH) && (c->data[2] == 2u) && (c->data[3] == 0x11u)) {
			/* run_pass() sets FNR = 0xE000 | (tick & 0x7FF) before the pass. */
			CHECK(rd16(&c->data[62]) == (uint16_t)(0x2000u | (c->tick & 0x7FFu)));
			CHECK((c->data[63] & 0xC0u) == 0u);
			checked++;
		}
	}
	CHECK(checked > 20u);
	return 0;
}

/* Periodic CFG, CFG at every sync point (half-written sheet included) and
 * loss recovery, at 200 fps. */
static void script_cfg(uint32_t t)
{
	arg_heartbeat = 1u;
	touched_phys = (((t / 45u) % 4u) == 1u) ? (1ull << Flash.touch_sheet[(t / 45u) % 34u]) : 0u;
	if ((t % 1000u) == 10u) {
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, (t == 10u) ? 2u : 1u, 0u);
	}
	if (t == 3000u) {
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 2u, 0u);	/* resync */
	}
	if (t == 4000u) {
		for (uint8_t i = 0u; i < 17u; i++) {	/* first half of a new sheet */
			uint8_t a = Flash.touch_sheet[i];
			Flash.touch_sheet[i] = Flash.touch_sheet[33u - i];
			Flash.touch_sheet[33u - i] = a;
		}
	}
	if (t == 4003u) {
		Flash.touch_threshold[33] = 1777u;
	}
	if (t == 5000u) {
		/* The ring fills (loss, then recovery); shorter than the 50 ms
		 * in-flight watchdog, so no report is aborted. */
		touch_stall_until = tick + 45u;
	}
	/* Two reports per frame through the stall (see script_publish). */
	if ((t >= 4990u) && (t < 5050u)) {
		touched_phys = (((t / 10u) & 1u) != 0u) ? (1ull << Flash.touch_sheet[5]) : 0u;
	}
}

static int case_cfg_records(void)
{
	const uint32_t t0 = 90000u;
	uint32_t spans, replayed, matches;

	world_reset(t0);
	psoc_period = 10u;
	for (uint32_t i = 0u; i < 9000u; i++) {
		run_pass(script_cfg, t0);
	}
	psoc_period = 0u;
	for (uint32_t i = 0u; i < 100u; i++) {
		run_pass(NULL, t0);
	}
	print_counters();
	CHECK(tt.ring_drop_total >= 1u);
	CHECK(replay_trace(&spans, &replayed, &matches) == 0);
	CHECK(replayed > 500u);
	CHECK(invariants_ok());
	return 0;
}

/* A 0x08 sheet write remaps an ACTIVE hold onto a standard channel: only a
 * checkpoint with every freeze value replays what follows. */
static void script_remap(uint32_t t)
{
	arg_heartbeat = 1u;
	if ((t % 1000u) == 10u) {
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, (t == 10u) ? 2u : 1u, 16u);
	}
	/* Logical 0 (hold) is held from 500 ms on, on its physical channel. */
	if ((t >= 500u) && (t < 2500u)) {
		touched_phys = 1ull << 3;
	} else {
		touched_phys = 0u;
	}
	if (t == 1000u) {
		/* The hold's physical channel 3 swaps with logical 10's. */
		uint8_t i10 = 10u;
		uint8_t i0 = 0u;
		uint8_t a = Flash.touch_sheet[i0];
		Flash.touch_sheet[i0] = Flash.touch_sheet[i10];
		Flash.touch_sheet[i10] = a;
	}
}

static int case_checkpoint_remap(void)
{
	const uint32_t t0 = 100000u;
	uint32_t spans, replayed, matches;

	world_reset(t0);
	for (uint8_t i = 0u; i < CAPSENSE_CHANNEL_COUNT; i++) {
		Flash.touch_sheet[i] = i;
	}
	Flash.touch_sheet[0] = 3u;
	Flash.touch_sheet[3] = 0u;
	psoc_period = 20u;
	for (uint32_t i = 0u; i < 4000u; i++) {
		run_pass(script_remap, t0);
	}
	psoc_period = 0u;
	for (uint32_t i = 0u; i < 100u; i++) {
		run_pass(NULL, t0);
	}
	print_counters();
	/* The hold of logical 0 was active across the remap. */
	CHECK(replay_trace(&spans, &replayed, &matches) == 0);
	CHECK((matches >= 5u) && (replayed >= 100u));
	CHECK(invariants_ok());
	return 0;
}

/* SIM builds: frames from the simulator carry the SIM flag, CFG_ID the sim
 * build bit. */
static int case_sim_flags(void)
{
	const uint32_t t0 = 110000u;

	world_reset(t0);
	fake_sim_enabled = 1u;
	fake_frame_is_sim = 1u;
	psoc_period = 5u;
	for (uint32_t i = 0u; i < 1500u; i++) {
		run_pass(script_steady, t0);
	}
	print_counters();
	CHECK(invariants_ok());
	return 0;
}

/* A holder that dies without op=0: the trace stops 3 s after its last
 * refresh; what is queued drains, no STATUS follows. An op=0 stops it at
 * once. */
static uint32_t last_refresh_t;
static int refresh_until_t;

static void script_holder_dies(uint32_t t)
{
	arg_heartbeat = 1u;
	touched_phys = (((t / 90u) % 2u) != 0u) ? (1ull << Flash.touch_sheet[3]) : 0u;
	if (((t % 1000u) == 10u) && ((int)t < refresh_until_t)) {
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, (t == 10u) ? 2u : 1u, 16u);
		last_refresh_t = t;
	}
}

static int trace_submits_after(uint32_t tick_from, uint32_t *last_tick, uint32_t *status_after)
{
	int n = 0;

	*last_tick = 0u;
	*status_after = 0u;
	for (uint32_t i = 0u; i < captured_count; i++) {
		const capture_t *c = &captured[i];
		if ((c->ep == EP_TOUCH) && (c->data[2] == 2u)) {
			if (c->tick >= tick_from) {
				n++;
				if (c->data[3] == 0x28u) {
					(*status_after)++;
				}
			}
			*last_tick = c->tick;
		}
	}
	return n;
}

static int case_lease_expiry_stops_the_stream(void)
{
	const uint32_t t0 = 120000u;
	uint32_t last_tick, status_after;
	int after;

	quiet_output = 1;
	world_reset(t0);
	psoc_period = 10u;
	refresh_until_t = 2500;
	for (uint32_t i = 0u; i < 8000u; i++) {
		run_pass(script_holder_dies, t0);
	}
	/* Last refresh at t=2010: live until 5010, then at most the queue. */
	CHECK(last_refresh_t == 2010u);
	after = trace_submits_after(t0 + last_refresh_t + 3000u, &last_tick, &status_after);
	CHECK(after <= 8 + 6);
	CHECK(status_after == 0u);
	CHECK(last_tick < t0 + last_refresh_t + 3000u + 50u);
	CHECK(tt.lease_armed == 0u);

	/* op=0 from a tool: nothing new is recorded from the next frame on. */
	world_reset(t0);
	refresh_until_t = 100000;
	for (uint32_t i = 0u; i < 1500u; i++) {
		run_pass(script_holder_dies, t0);
	}
	lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, 0u, 0u);
	{
		uint32_t stop_tick = tick;
		uint32_t frames = tt.frame_seq;
		for (uint32_t i = 0u; i < 200u; i++) {
			run_pass(NULL, t0);
		}
		CHECK(tt.frame_seq > frames);	/* frames still counted */
		after = trace_submits_after(stop_tick + 1u, &last_tick, &status_after);
		CHECK(after <= 8 + 6);
		CHECK(status_after == 0u);
		CHECK(last_tick < stop_tick + 60u);
	}
	CHECK(invariants_ok());
	return 0;
}

/* ---- SOF-placed passes and one-report frames ----------------------------- */

/* PSoC at 333 fps sending 12-bit scans, SOF-placed passes: the trace gets
 * slots 2, 3 and 4 and nearly every frame is one report, so every frame is
 * recorded. The game path changes at 3 s (a STATUS goes out for it). */
static void script_fast(uint32_t t)
{
	arg_heartbeat = (uint8_t)(t < 3000u);
	touched_phys = 0u;
	if (((t / 90u) % 3u) != 0u) {
		touched_phys |= 1ull << Flash.touch_sheet[(t / 90u) % 34u];
		touched_phys |= 1ull << Flash.touch_sheet[32u + ((t / 500u) & 1u)];
	}
	if ((t % 1000u) == 10u) {
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, (t == 10u) ? 2u : 1u, 64u);
	}
}

static int case_synced_fast(void)
{
	const uint32_t t0 = 110000u;
	uint32_t spans, replayed, matches;

	world_reset(t0);
	synced_passes = 1;
	psoc_bits12 = 1;
	psoc_period = 0u;
	for (uint32_t i = 0u; i < 6000u; i++) {
		if ((i % 3u) == 0u) {
			psoc_emit();
		}
		run_pass(script_fast, t0);
	}
	for (uint32_t i = 0u; i < 100u; i++) {
		run_pass(NULL, t0);
	}
	print_counters();
	printf("X missed_total %u\n", (unsigned)pass.missed_total);
	CHECK(invariants_ok());
	CHECK(tt.ring_drop_total == 0u);
	CHECK(replay_trace(&spans, &replayed, &matches) == 0);
	CHECK(frame_count >= 1990u);		/* 2000 frames, a few before the lease */
	CHECK(frame_p_abs * 10u > frame_count * 9u);
	CHECK(pass.missed_total == 0u);
	return 0;
}

/* The host polls inside the SOF-placed pass: every report waits a pass, and
 * after 1024 passes the passes move to the next position, once. */
static int case_pass_moves(void)
{
	const uint32_t t0 = 120000u;

	world_reset(t0);
	synced_passes = 1;
	late_host = 1;
	psoc_period = 5u;
	for (uint32_t i = 0u; i < 3000u; i++) {
		run_pass(NULL, t0);
	}
	print_counters();
	printf("X pass_moves %u\n", (unsigned)pass_moves);
	printf("X missed_total %u\n", (unsigned)pass.missed_total);
	CHECK(pass_moves == 1u);
	CHECK(pass_position == 1u);
	CHECK(late_host == 0);
	CHECK(pass.missed_total > 500u);
	CHECK(invariants_ok());
	return 0;
}

/* Values at the edges of the two FRAME_P encodings, one frame each: which
 * encoding each gets, and (tests/test_touch_trace.py) that every frame
 * decodes to what the algorithm consumed. */
#define EDGE_FRAMES 31u
static uint16_t edge_values[CAPSENSE_CHANNEL_COUNT];
static const uint8_t edge_expected[EDGE_FRAMES] = {
	0xA0u, 0xA0u, 0xA0u, 0xA0u, 0xA0u, 0xA0u, 0xA0u, 0xA0u, 0xA0u, 0xA0u,	/* ABS12 << 4 */
	0x80u, 0x80u, 0x80u, 0x80u, 0x80u, 0x80u, 0x80u, 0x80u, 0x80u, 0x80u,	/* ABS12 */
	0x11u,		/* 30000 after ~120: fits neither */
	0xC0u, 0xC0u,	/* DELTA12 +2047, -2048 */
	0x11u,		/* +2048 */
	0x11u,		/* multiples of 4 above 16383, after odd values */
	0xD0u, 0xD0u,	/* DELTA12 << 2: +2047, -2048 */
	0xA0u,		/* all zero */
	0xA0u,		/* 0xFFF0 */
	0xC0u,		/* 0xFFFF: +15 */
	0x80u,		/* 1 */
};

static void edge_frame(uint32_t k)
{
	for (uint8_t c = 0u; c < CAPSENSE_CHANNEL_COUNT; c++) {
		uint32_t v;
		if (k < 10u) {
			v = 0x1000u + 16u * c;
		} else if (k < 20u) {
			v = 100u + c + k;
		} else if (k < 24u) {
			v = 30000u + c;
			if (c == 0u) {
				v = (k == 20u) ? 30000u : (k == 21u) ? 32047u : (k == 22u) ? 29999u : 32047u;
			}
		} else if (k < 27u) {
			v = 40000u + 4u * c;
			if ((c == 5u) && (k > 24u)) {
				v = (k == 25u) ? (40020u + 4u * 2047u) : (40020u + 4u * 2047u - 4u * 2048u);
			}
		} else if (k == 27u) {
			v = 0u;
		} else if (k == 28u) {
			v = 0xFFF0u;
		} else if (k == 29u) {
			v = 0xFFFFu;
		} else {
			v = 1u;
		}
		edge_values[c] = (uint16_t)v;
	}
}

static void script_edges(uint32_t t)
{
	arg_heartbeat = 1u;
	if ((t % 1000u) == 10u) {
		lease(SERIAL_COMMAND_TRANSPORT_VENDOR_HID, 2u, (t == 10u) ? 2u : 1u, 0u);
	}
}

static int case_frame_p_edges(void)
{
	const uint32_t t0 = 130000u;
	uint32_t spans, replayed, matches;
	uint32_t first = 0u;

	world_reset(t0);
	synced_passes = 1;
	psoc_period = 0u;
	for (uint32_t i = 0u; i < 1500u; i++) {
		if ((i % 5u) == 0u) {
			uint32_t k = (i / 5u) - 40u;
			if ((i >= 200u) && (k < EDGE_FRAMES)) {
				if (k == 0u) {
					first = tt.frame_seq + 1u;
				}
				edge_frame(k);
				psoc_values = edge_values;
			} else {
				psoc_values = NULL;
			}
			psoc_emit();
		}
		run_pass(script_edges, t0);
	}
	print_counters();
	CHECK(invariants_ok());
	CHECK(first != 0u);
	CHECK(replay_trace(&spans, &replayed, &matches) == 0);
	for (uint32_t k = 0u; k < EDGE_FRAMES; k++) {
		const frame_rec_t *f = frame_at(first + k);
		CHECK(f != NULL);
		uint8_t via = ((f->via & 0x80u) != 0u) ? (uint8_t)(f->via & 0xFCu) : f->via;
		if (via != edge_expected[k]) {
			fprintf(stderr, "edge frame %u: via %02x, expected %02x\n", (unsigned)k,
					f->via, edge_expected[k]);
			return 1;
		}
	}
	printf("X edge_first %u\n", (unsigned)first);
	return 0;
}

/* The session of case 0 on SOF-placed passes, no lease: the pass clock
 * counts frames, and one frame per millisecond gives every endpoint the
 * bytes and passes of case 0. */
static int case_session_synced_no_lease(void)
{
	const uint32_t t0 = 100000u;

	lease_holder = 0;
	world_reset(t0);
	synced_passes = 1;
	for (uint32_t i = 0u; i < 10000u; i++) {
		run_pass(script_session, t0);
	}
	psoc_period = 0u;
	for (uint32_t i = 0u; i < 50u; i++) {
		run_pass(NULL, t0);
	}
	print_counters();
	return 0;
}
#endif

int main(int argc, char **argv)
{
	int test = (argc > 1) ? atoi(argv[1]) : -1;

#ifdef TT_HAVE_TRACE
	if (argc > 2) {
		overload_fps = (uint32_t)atoi(argv[2]);
	}
#endif
	setvbuf(stdout, NULL, _IOFBF, 1u << 20);
	switch (test) {
	case 0: return case_session_no_lease();
#ifdef TT_HAVE_TRACE
	case 1: return case_session_lease();
	case 2: return case_session_slot3_skip();
	case 3: return case_watchdog_abort_of_a_trace_report();
	case 4: return case_bus_reset_with_a_trace_report_in_flight();
	case 5: return case_lease_semantics();
	case 6: return case_overload();
	case 7: return case_busy_retry_keeps_trace_seq();
	case 8: return case_publish_records();
	case 9: return case_boot_id();
	case 10: return case_send_fn();
	case 11: return case_cfg_records();
	case 12: return case_checkpoint_remap();
	case 13: return case_sim_flags();
	case 14: return case_lease_expiry_stops_the_stream();
	case 15: return case_synced_fast();
	case 16: return case_pass_moves();
	case 17: return case_frame_p_edges();
	case 18: return case_session_synced_no_lease();
#endif
	default:
		fprintf(stderr, "unknown case %d\n", test);
		return 2;
	}
}
