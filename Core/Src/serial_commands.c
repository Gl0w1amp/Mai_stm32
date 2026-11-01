/*
 * serial_commands.c
 *
 * Table-driven command dispatch for parsed CDC serial frames.
 */

#include "serial_commands.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "main.h"
#include "LED.h"
#include "capsense.h"
#include "dfu_jump.h"
#include "flash.h"
#include "debug_mode.h"
#include "app_state.h"
#include "input_snapshot.h"
#include "serial_reports.h"
#include "benchmark.h"
#include "serial_checksum.h"
#include "byte_pack.h"
#include "critical_section.h"
#include "usbd_desc.h"
#include "usbd_hid_custom_if.h"
#include "usb_reporter.h"
#include "reset_guard.h"
#include "button.h"
#include "touch_trace.h"
#include <string.h>

#define BENCHMARK_EVENT_PAYLOAD 8u
#define BENCHMARK_EVENT_DELAY_MS_DEFAULT 10u
#define BENCHMARK_QUIET_PERIOD_MS 30u
#define TOUCH_CHANNEL_COUNT 34u
#define DELAY_SETTING_COUNT 2u
#define DELAY_SETTING_MAX 9u
#define HEART_BEAT_HOLD_MS 300u
/* Upper bounds of the wait for a reset/jump ack: the blind delays these
 * commands used before (see serial_wait_ack_sent). */
#define RESET_ACK_WAIT_MS 100u
#define JUMP_ACK_WAIT_MS 200u
/* Covers a host that polls its port every 10-20 ms on a 15.6 ms Windows timer;
 * one that keeps a read pending (hidapi) has the ack as soon as it completes. */
#define ACK_READ_GRACE_MS 50u
#define RECOVERY_STATS_LAYOUT_VERSION 1u
#define RECOVERY_STATS_FLAG_WATCHDOG_RUNNING 0x01u
#define RECOVERY_STATS_FLAG_SAFE_MODE 0x02u

typedef struct {
	const uint8_t *data;
	uint8_t len;
	uint8_t transport;
	uint64_t dispatch_cycles;
} serial_command_context_t;

typedef void (*serial_command_handler_fn)(const serial_command_context_t *ctx);

typedef struct {
	uint8_t command;
	serial_command_handler_fn handler;
} serial_command_entry_t;

extern const char VERSION[];
extern osThreadId CommandTaskHandle;
extern volatile uint8_t benchmark_event_pending;
extern volatile uint32_t benchmark_event_due_ms;
extern volatile uint32_t benchmark_event_sequence;
extern volatile uint8_t benchmark_event_transport;
extern volatile uint8_t touch_scan_flag;

/* Heartbeat from any transport: suppresses the key mapping, refuses debug mode. */
static volatile uint32_t heart_beat_deadline_ms = 0;
static volatile uint8_t heart_beat_armed = 0;
/* Heartbeat that came in on the COM port: the only one that picks the binary
 * CDC live stream, because only the port's owner can send it there. */
static volatile uint32_t heart_beat_cdc_deadline_ms = 0;
static volatile uint8_t heart_beat_cdc_armed = 0;

static void heart_beat_hold_refresh(volatile uint32_t *deadline_ms,
		volatile uint8_t *armed)
{
	/* Deadline and latch change together: UsbTx_Task preempts the refreshing
	 * task, and must never pair armed=1 with the previous deadline or clear
	 * a latch that was just re-armed. */
	uint32_t primask = critical_section_enter();

	*deadline_ms = HAL_GetTick() + HEART_BEAT_HOLD_MS;
	*armed = 1u;
	critical_section_exit(primask);
}

static uint8_t heart_beat_hold_active(volatile uint32_t *deadline_ms,
		volatile uint8_t *armed)
{
	uint8_t active = 0u;
	uint32_t primask = critical_section_enter();

	/* The signed difference alone turns positive again 2^31 ms (24.86 days)
	 * after the last refresh, which suppressed normal key mapping until the
	 * tick wrapped. Latch the expiry so a stale deadline is never compared
	 * again. */
	if (*armed != 0u) {
		if ((int32_t)(*deadline_ms - HAL_GetTick()) > 0) {
			active = 1u;
		} else {
			*armed = 0u;
		}
	}
	critical_section_exit(primask);

	return active;
}

void heart_beat_refresh(void)
{
	heart_beat_hold_refresh(&heart_beat_deadline_ms, &heart_beat_armed);
}

uint8_t heart_beat_active(void)
{
	return heart_beat_hold_active(&heart_beat_deadline_ms, &heart_beat_armed);
}

static void heart_beat_cdc_refresh(void)
{
	heart_beat_hold_refresh(&heart_beat_cdc_deadline_ms, &heart_beat_cdc_armed);
}

uint8_t heart_beat_cdc_active(void)
{
	return heart_beat_hold_active(&heart_beat_cdc_deadline_ms,
			&heart_beat_cdc_armed);
}

uint8_t controller_role_normalize(uint8_t role)
{
	return (role == 2u) ? 2u : 1u;
}

void command_notify_ready_from_isr(void)
{
	BaseType_t higher_priority_task_woken = pdFALSE;

	if (CommandTaskHandle == NULL) {
		return;
	}

	vTaskNotifyGiveFromISR((TaskHandle_t) CommandTaskHandle, &higher_priority_task_woken);
	portYIELD_FROM_ISR(higher_priority_task_woken);
}

/* Reset and jump commands used to reset a blind 100/200 ms after queueing their
 * ack, gone out or not. Hold the reset until the ack has left on the transport
 * it was queued on, then give the host ACK_READ_GRACE_MS: a completed transfer
 * has only reached the host's driver, and what the program has not read yet is
 * lost with the device. limit_ms bounds the whole wait and is the old delay, so
 * a host that never collects the ack (COM port closed, endpoint not polled)
 * waits no longer than before and Command_Task stays far inside the watchdog
 * window. */
static void serial_wait_ack_sent(uint8_t transport, uint32_t limit_ms)
{
	uint32_t start = HAL_GetTick();
	uint32_t elapsed = 0u;

	while (usb_reporter_reply_pending(transport) != 0u) {
		if (elapsed >= limit_ms) {
			return;
		}
		osDelay(1);
		elapsed = HAL_GetTick() - start;
	}
	if (elapsed < limit_ms) {
		osDelay(((limit_ms - elapsed) < ACK_READ_GRACE_MS) ?
				(limit_ms - elapsed) : ACK_READ_GRACE_MS);
	}
}

/* EXIT_DEBUG_MODE without its reply. Leaving debug mode returns the device to
 * normal operation without forcing a USB disconnect/re-enumeration cycle. */
static void serial_debug_mode_leave(void)
{
	debug_flag = 0u;
	debug_stream_mode = SERIAL_DEBUG_STREAM_MODE_FOCUS;
	mai2_hid_raw_debug_reset();
	if (LED_StateLock() != 0u) {
		(void)LED_SetMode(LED_MODE_AUTO, HAL_GetTick());
		LED_StateUnlock();
	}
}

/* Debug mode stops what a game reads: RAW_34 stops the MI_01 button/touch
 * report the IO DLL plays on, and every debug mode silences the live stream on
 * the COM port. A game session that starts while the board is in debug mode (a
 * heartbeat, or the game's {RSET} {HALT} {STAT} on the COM port) ends it. No
 * reply: nobody asked for one; the host that opened debug mode only sees its
 * debug stream stop. EXIT_DEBUG_MODE uses it too, so a late one from that host
 * changes nothing. */
static void serial_debug_mode_end_for_game(void)
{
	if (debug_flag != 0u) {
		serial_debug_mode_leave();
	}
}

/* A game session uses the controller: an IO DLL heartbeats (any transport), or
 * a game opened the COM port itself and reads its touch frames there.
 * touch_scan_flag alone does not show the latter, it outlives the game
 * (closing the port does not clear it); a program collecting CDC IN does. A
 * command that came in on the COM port was written by the port's one owner
 * (Windows opens a COM port exclusively), so no game reads the port then. */
static uint8_t serial_game_session_active(uint8_t transport)
{
	if (heart_beat_active() != 0u) {
		return 1u;
	}
	return (uint8_t)((touch_scan_flag != 0u) &&
			(transport != SERIAL_COMMAND_TRANSPORT_CDC) &&
			(usb_reporter_cdc_reader_active() != 0u));
}

static void handle_serial_cmd_led(const serial_command_context_t *ctx)
{
	/* Intentional no-op ack: legacy LED opcode is accepted but not acted on. */
	return;
}

/* LED_BUTTON (0x14) payload layouts, 8 button LEDs each. The payload length is
 * the only thing that tells them apart, so it has to match one exactly.
 * Affine_IO sends 56 over vendor HID and 24 over CDC, the C IO DLLs send 24. */
#define LED_BUTTON_LEN_RGB 24u		/* 8 x [R G B], shown at once */
#define LED_BUTTON_LEN_RGB_SPEED 25u	/* 8 x [R G B] + one Speed for all 8 */
#define LED_BUTTON_LEN_RGBS 32u		/* 8 x [R G B Speed] */
#define LED_BUTTON_LEN_FADE 56u		/* 8 x [startR G B targetR G B Speed] */

static void handle_serial_cmd_led_button(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;

	/* Every length from 24 up that was not a known layout used to be read as
	 * "24 colour bytes + Speed": a host sending a layout this firmware does not
	 * know (the 56-byte one, up to v1.3.2) got garbage colours and lost the
	 * local LED mode to host control. Such a frame is dropped like any other
	 * malformed frame here: no render, no host control, no lock taken, and no
	 * reply - LED_BUTTON never replies. */
	switch (rxBuffer[2]) {
	case LED_BUTTON_LEN_FADE:
		if (LED_StateLock() != 0u) {
			LED_update_button_rgb_fade(rxBuffer + 3, 8u);
			LED_StateUnlock();
		}
		break;
	case LED_BUTTON_LEN_RGBS:
		if (LED_StateLock() != 0u) {
			LED_update_button_rgb_speed(rxBuffer + 3, 8u);
			LED_StateUnlock();
		}
		break;
	case LED_BUTTON_LEN_RGB:
	case LED_BUTTON_LEN_RGB_SPEED:
		if (LED_StateLock() != 0u) {
			LED_SetButtonFrame(rxBuffer + 3);
			LED_update_button((rxBuffer[2] == LED_BUTTON_LEN_RGB_SPEED) ?
					rxBuffer[3u + LED_BUTTON_LEN_RGB] : 0u);
			LED_StateUnlock();
		}
		break;
	default:
		break;
	}
}

static void handle_serial_cmd_led_billboard(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 24){
		return;
	}
	/* Accepted no-op: the billboard frame buffer was write-only and
	 * never rendered, so the validated payload is intentionally
	 * dropped. */
	return;
}

static void handle_serial_cmd_led_pwm(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] < 3){
		return;
	}
	if (LED_StateLock() != 0u) {
		FET_LED_Update(rxBuffer[3],rxBuffer[4],rxBuffer[5]);
		LED_StateUnlock();
	}
	return;
}

static void serial_send_led_status_response(uint8_t command, uint8_t ok)
{
	LED_Status status;
	uint8_t p[9] = {0};

	if (LED_StateLock() != 0u) {
		LED_StatusSnapshot(&status, HAL_GetTick());
		LED_StateUnlock();
	} else {
		memset(&status, 0, sizeof(status));
		ok = 0u;
	}
	p[0] = ok;
	p[1] = status.mode;
	p[2] = status.host_active;
	p[3] = status.idle_effect;
	p[4] = status.idle_brightness;
	put_u16le(&p[5], status.host_timeout_ms);
	put_u16le(&p[7], status.host_remaining_ms);
	serial_reply_emit(command, p, 9u);
}

static void handle_serial_cmd_led_mode(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	uint8_t payload_len = rxBuffer[2];
	uint8_t ok = 1u;

	if (payload_len == 1u) {
		if (LED_StateLock() != 0u) {
			ok = LED_SetMode(rxBuffer[3], HAL_GetTick());
			LED_StateUnlock();
		} else {
			ok = 0u;
		}
	} else if (payload_len != 0u) {
		ok = 0u;
	}

	serial_send_led_status_response(SERIAL_CMD_LED_MODE, ok);
}

static void handle_serial_cmd_led_config(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	uint8_t payload_len = rxBuffer[2];
	uint8_t ok = 1u;

	if (payload_len == 4u) {
		uint16_t timeout_ms = (uint16_t)rxBuffer[5] |
				(uint16_t)((uint16_t)rxBuffer[6] << 8);
		if (LED_StateLock() != 0u) {
			ok = LED_ConfigSet(rxBuffer[3], rxBuffer[4], timeout_ms);
			LED_StateUnlock();
		} else {
			ok = 0u;
		}
	} else if (payload_len != 0u) {
		ok = 0u;
	}

	serial_send_led_status_response(SERIAL_CMD_LED_CONFIG, ok);
}

static void handle_serial_cmd_get_capsense_uart_stats(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	capsense_uart_stats_t stats;
	serial_frame_builder_t b;

	if (!serial_stats_reset_guard(rxBuffer, capsense_uart_stats_reset)) {
		return;
	}

	capsense_uart_stats_get(&stats);

	sfb_begin(&b, SERIAL_CMD_GET_CAPSENSE_UART_STATS);
	sfb_put(&b, &stats.checksum_accept_count, sizeof(stats.checksum_accept_count));
	sfb_put(&b, &stats.rolling_checksum_accept_count, sizeof(stats.rolling_checksum_accept_count));
	sfb_put(&b, &stats.legacy_accept_count, sizeof(stats.legacy_accept_count));
	sfb_put(&b, &stats.short_packet_count, sizeof(stats.short_packet_count));
	sfb_put(&b, &stats.empty_packet_count, sizeof(stats.empty_packet_count));
	sfb_put(&b, &stats.parse_fail_count, sizeof(stats.parse_fail_count));
	sfb_put(&b, &stats.uart_error_count, sizeof(stats.uart_error_count));
	sfb_put(&b, &stats.auto_reset_count, sizeof(stats.auto_reset_count));
	sfb_put_u8(&b, stats.protocol_version);
	sfb_put_u8(&b, stats.legacy_payload_offset);
	sfb_put_u8(&b, stats.rx_failure_streak);
	sfb_finish_emit(&b);
}

static void handle_serial_cmd_get_usb_cdc_stats(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	usb_cdc_tx_stats_t stats;
	uint32_t high_depth = 0;
	uint32_t low_depth = 0;
	serial_frame_builder_t b;

	if (!serial_stats_reset_guard(rxBuffer, usb_cdc_tx_stats_reset)) {
		return;
	}

	usb_cdc_tx_stats_snapshot(&stats, &high_depth, &low_depth);

	sfb_begin(&b, SERIAL_CMD_GET_USB_CDC_STATS);
	sfb_put(&b, &stats.high_enqueued_count, sizeof(stats.high_enqueued_count));
	sfb_put(&b, &stats.low_enqueued_count, sizeof(stats.low_enqueued_count));
	sfb_put(&b, &stats.high_drop_count, sizeof(stats.high_drop_count));
	sfb_put(&b, &stats.low_drop_count, sizeof(stats.low_drop_count));
	sfb_put(&b, &stats.tx_ok_count, sizeof(stats.tx_ok_count));
	sfb_put(&b, &stats.tx_busy_retry_count, sizeof(stats.tx_busy_retry_count));
	sfb_put(&b, &stats.tx_fail_retry_count, sizeof(stats.tx_fail_retry_count));
	sfb_put(&b, &stats.tx_giveup_count, sizeof(stats.tx_giveup_count));
	sfb_put(&b, &stats.last_tx_latency_ms, sizeof(stats.last_tx_latency_ms));
	sfb_put(&b, &stats.max_tx_latency_ms, sizeof(stats.max_tx_latency_ms));
	sfb_put(&b, &stats.last_retry_count, sizeof(stats.last_retry_count));
	sfb_put(&b, &stats.max_retry_count, sizeof(stats.max_retry_count));
	sfb_put(&b, &high_depth, sizeof(high_depth));
	sfb_put(&b, &low_depth, sizeof(low_depth));
	sfb_finish_emit(&b);
}

static void handle_serial_cmd_get_touch_hid_stats(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	usb_touch_hid_stats_t stats;
	serial_frame_builder_t b;

	if (!serial_stats_reset_guard(rxBuffer, usb_reporter_touch_hid_stats_reset)) {
		return;
	}

	usb_reporter_touch_hid_stats_snapshot(&stats);

	sfb_begin(&b, SERIAL_CMD_GET_TOUCH_HID_STATS);
	sfb_put(&b, &stats.frame_start_count, sizeof(stats.frame_start_count));
	sfb_put(&b, &stats.part_send_ok_count, sizeof(stats.part_send_ok_count));
	sfb_put(&b, &stats.busy_retry_count, sizeof(stats.busy_retry_count));
	sfb_put(&b, &stats.not_ready_retry_count, sizeof(stats.not_ready_retry_count));
	sfb_put(&b, &stats.send_fail_count, sizeof(stats.send_fail_count));
	sfb_put(&b, &stats.stale_drop_count, sizeof(stats.stale_drop_count));
	sfb_put(&b, &stats.last_frame_interval_ms, sizeof(stats.last_frame_interval_ms));
	sfb_put(&b, &stats.max_frame_interval_ms, sizeof(stats.max_frame_interval_ms));
	sfb_put(&b, &stats.last_part_latency_ms, sizeof(stats.last_part_latency_ms));
	sfb_put(&b, &stats.max_part_latency_ms, sizeof(stats.max_part_latency_ms));
	sfb_put(&b, &stats.dropped_frames, sizeof(stats.dropped_frames));
	sfb_put_u8(&b, stats.pending);
	sfb_put_u8(&b, stats.part_index);
	sfb_put_u8(&b, stats.in_ready);
	sfb_put_u8(&b, stats.reserved);
	sfb_finish_emit(&b);
}

static void handle_serial_cmd_get_capsense_debug_stats(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	capsense_debug_stats_t stats;
	serial_frame_builder_t b;

	if (!serial_stats_reset_guard(rxBuffer, capsense_debug_stats_reset)) {
		return;
	}

	capsense_debug_stats_get(&stats);

	sfb_begin(&b, SERIAL_CMD_GET_CAPSENSE_DEBUG_STATS);
	sfb_put(&b, &stats.service_call_count, sizeof(stats.service_call_count));
	sfb_put(&b, &stats.emit_batch_count, sizeof(stats.emit_batch_count));
	sfb_put(&b, &stats.enqueue_attempt_count, sizeof(stats.enqueue_attempt_count));
	sfb_put(&b, &stats.enqueue_success_count, sizeof(stats.enqueue_success_count));
	sfb_put_u8(&b, stats.last_queue_slots);
	sfb_put_u8(&b, stats.last_debug_flag);
	sfb_put_u8(&b, stats.last_debug_stream_mode);
	sfb_put_u8(&b, stats.last_enqueue_success_mask);
	sfb_finish_emit(&b);
}

static void handle_serial_cmd_get_recovery_stats(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	reset_guard_info_t guard;
	capsense_uart_stats_t capsense;
	led_ws2812_recovery_stats_t led;
	usb_reporter_watchdog_stats_t usb;
	button_reclosure_stats_t reclosure;
	serial_frame_builder_t b;
	uint8_t flags = 0u;

	/* Read-only on purpose: the fault record and the recovery counters are the
	 * only evidence of a silent self-recovery, so this command has no reset
	 * form. Two counters still share the reset of their legacy stats frame:
	 * 0x19 01 clears cdc_abort_count and 0x29 01 clears touch_abort_count. */
	if (rxBuffer[2] != 0u) {
		return;
	}

	reset_guard_get_info(&guard);
	capsense_uart_stats_get(&capsense);
	led_ws2812_recovery_stats_get(&led);
	usb_reporter_watchdog_stats_get(&usb);
	button_reclosure_stats_get(&reclosure);

	if (guard.watchdog_running != 0u) {
		flags |= RECOVERY_STATS_FLAG_WATCHDOG_RUNNING;
	}
	if (guard.safe_mode != 0u) {
		flags |= RECOVERY_STATS_FLAG_SAFE_MODE;
	}

	/* Hosts key on the leading layout byte and must ignore trailing bytes they
	 * do not know: grow this frame by appending only, never reorder. The
	 * reply travels as one 64-byte Vendor HID report or CDC packet, so 60
	 * payload bytes is the ceiling. */
	sfb_begin(&b, SERIAL_CMD_GET_RECOVERY_STATS);
	sfb_put_u8(&b, RECOVERY_STATS_LAYOUT_VERSION);
	sfb_put_u8(&b, guard.last_reset_cause);
	sfb_put_u8(&b, guard.last_fault_reason);
	sfb_put_u8(&b, guard.consecutive_unhealthy);
	sfb_put_u8(&b, flags);
	sfb_put(&b, &guard.last_fault_pc, sizeof(guard.last_fault_pc));
	sfb_put(&b, &guard.last_fault_lr, sizeof(guard.last_fault_lr));
	sfb_put(&b, &capsense.ambiguous_frame_count, sizeof(capsense.ambiguous_frame_count));
	sfb_put(&b, &led.dma_error_count, sizeof(led.dma_error_count));
	sfb_put(&b, &led.recovery_count, sizeof(led.recovery_count));
	sfb_put(&b, &led.timeout_recovery_count, sizeof(led.timeout_recovery_count));
	sfb_put(&b, &usb.cdc_abort_count, sizeof(usb.cdc_abort_count));
	sfb_put(&b, &usb.custom_abort_count, sizeof(usb.custom_abort_count));
	sfb_put(&b, &usb.vendor_abort_count, sizeof(usb.vendor_abort_count));
	sfb_put(&b, &usb.keyboard_abort_count, sizeof(usb.keyboard_abort_count));
	sfb_put(&b, &usb.touch_abort_count, sizeof(usb.touch_abort_count));
	sfb_put(&b, &reclosure.swallowed_count, sizeof(reclosure.swallowed_count));
	sfb_put(&b, &reclosure.delayed_count, sizeof(reclosure.delayed_count));
	sfb_finish_emit(&b);
}

static void handle_serial_cmd_get_controller_role(const serial_command_context_t *ctx)
{
	uint16_t pid = USBD_GetControllerPid();
	uint8_t p[3] = {
		controller_role_normalize(Flash.controller_role),
		(uint8_t) (pid & 0xFFu),
		(uint8_t) ((pid >> 8) & 0xFFu)
	};

	serial_reply_emit(SERIAL_CMD_GET_CONTROLLER_ROLE, p, 3u);
}

static void handle_serial_cmd_set_controller_role(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	uint8_t requested_role;
	uint8_t applied_role;
	uint8_t ok = 0;
	uint8_t p[2] = {0, 0};

	if(rxBuffer[2] != 1){
		return;
	}

	requested_role = rxBuffer[3];
	if ((requested_role == 1u) || (requested_role == 2u)) {
		applied_role = controller_role_normalize(requested_role);
		if (flash_set_controller_role(applied_role) != 0u) {
			player = applied_role;
			USBD_SetControllerRole(applied_role);
			ok = 1u;
			p[0] = applied_role;
			p[1] = ok;
		} else {
			p[0] = requested_role;
			p[1] = ok;
		}
	} else {
		p[0] = requested_role;
		p[1] = ok;
	}

	serial_reply_emit(SERIAL_CMD_SET_CONTROLLER_ROLE, p, 2u);

	if (ok != 0u) {
		serial_wait_ack_sent(ctx->transport, RESET_ACK_WAIT_MS);
		__disable_irq();
		/* Intentional reset, not a watchdog one (see reset_guard.h). */
		reset_guard_prepare_intentional_reset();
		NVIC_SystemReset();
	}
}

static void handle_serial_cmd_scan_start(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 0){
		return;
	}
	/* Intentional no-op ack: opcode is accepted but scanning is always on. */
	return;
}

static void handle_serial_cmd_scan_stop(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 0){
		return;
	}
	/* Intentional no-op ack: opcode is accepted but scanning is always on. */
	return;
}

static void handle_serial_cmd_read_mono_threshold(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 1){
		return;
	}
	if(rxBuffer[3] >= TOUCH_CHANNEL_COUNT){
		serial_send_simple_status(SERIAL_CMD_READ_MONO_THRESHOLD, 0u);
		return;
	}
	uint8_t p[3] = {0,0,0};
	p[0] = rxBuffer[3];
	memcpy(p + 1,&Flash.touch_threshold[p[0]],2);
	serial_reply_emit(SERIAL_CMD_READ_MONO_THRESHOLD, p, 3u);
}

static void handle_serial_cmd_write_mono_threshold(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 3){
		return;
	}
	if(rxBuffer[3] >= TOUCH_CHANNEL_COUNT){
		serial_send_simple_status(SERIAL_CMD_WRITE_MONO_THRESHOLD, 0u);
		return;
	}
	uint8_t index = rxBuffer[3];
	uint16_t value;
	memcpy(&value,&rxBuffer[4],2);
	uint8_t ok = flash_set_touch_threshold(index, value);
	serial_send_simple_status(SERIAL_CMD_WRITE_MONO_THRESHOLD, ok);
}

static void handle_serial_cmd_read_touch_sheet(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 0){
		return;
	}
	uint8_t p[34] = {0};
	for(uint8_t i = 0;i<TOUCH_CHANNEL_COUNT;i++){
		p[i] = Flash.touch_sheet[i];
	}
	serial_reply_emit(SERIAL_CMD_READ_TOUCH_SHEET, p, 34u);
}

static void handle_serial_cmd_write_touch_sheet(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 34){
		return;
	}
	if (flash_touch_sheet_valid(&rxBuffer[3]) == 0u) {
		serial_send_simple_status(SERIAL_CMD_WRITE_TOUCH_SHEET, 0u);
		return;
	}
	uint8_t ok = flash_set_touch_sheet(&rxBuffer[3]);
	serial_send_simple_status(SERIAL_CMD_WRITE_TOUCH_SHEET, ok);
}

static void handle_serial_cmd_read_delay_setting(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 1){
		return;
	}else{
		if(rxBuffer[3] >= DELAY_SETTING_COUNT){
			serial_send_simple_status(SERIAL_CMD_READ_DELAY_SETTING, 0u);
			return;
		}
		uint8_t p[2];
		p[0] = rxBuffer[3];
		p[1] = Flash.delay_setting[rxBuffer[3]];
		serial_reply_emit(SERIAL_CMD_READ_DELAY_SETTING, p, 2u);
		return;
	}
}

static void handle_serial_cmd_write_delay_setting(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 2){
		return;
	}else{
		if((rxBuffer[3] >= DELAY_SETTING_COUNT) ||
			(rxBuffer[4] > DELAY_SETTING_MAX)){
			uint8_t p[2] = {rxBuffer[3],0};
			serial_reply_emit(SERIAL_CMD_WRITE_DELAY_SETTING, p, 2u);
			return;
		}
		uint8_t index = rxBuffer[3];
		if (flash_set_delay_setting(index, rxBuffer[4]) != 0u) {
			uint8_t p[1] = {index};
			serial_reply_emit(SERIAL_CMD_WRITE_DELAY_SETTING, p, 1u);
		} else {
			uint8_t p[2] = {index,0};
			serial_reply_emit(SERIAL_CMD_WRITE_DELAY_SETTING, p, 2u);
		}
		return;
	}
}

static void handle_serial_cmd_reset(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 0){
		return;
	}
	// Send acknowledge before reset
	uint8_t one = 1u;
	serial_reply_emit(SERIAL_CMD_RESET, &one, 1u);
	serial_wait_ack_sent(ctx->transport, RESET_ACK_WAIT_MS);
	// Perform software reset
	__disable_irq();
	/* Intentional reset, not a watchdog one (see reset_guard.h). */
	reset_guard_prepare_intentional_reset();
	NVIC_SystemReset();
}

static void handle_serial_cmd_jump_to_dfu(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 0){
		return;
	}
	// Send acknowledge before jumping to DFU
	uint8_t one = 1u;
	serial_reply_emit(SERIAL_CMD_JUMP_TO_DFU, &one, 1u);
	serial_wait_ack_sent(ctx->transport, JUMP_ACK_WAIT_MS);

	// Request DFU mode and reset (more reliable method)
	Request_DFU_Mode_And_Reset();
}

static void handle_serial_cmd_jump_to_bootloader(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 0){
		return;
	}
	uint8_t one = 1u;
	serial_reply_emit(SERIAL_CMD_JUMP_TO_BOOTLOADER, &one, 1u);
	serial_wait_ack_sent(ctx->transport, JUMP_ACK_WAIT_MS);
	Request_Affine_Bootloader_And_Reset();
}

static void handle_serial_cmd_benchmark(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	uint8_t rxLen = ctx->len;
	uint64_t dispatch_cycles = ctx->dispatch_cycles;
	uint16_t expected_len = (uint16_t) rxBuffer[2] + 4;
	if (rxBuffer[2] > BENCHMARK_MAX_PAYLOAD || rxLen < expected_len) {
		return;
	}
	benchmark_quiet_arm(BENCHMARK_QUIET_PERIOD_MS);
	serial_send_benchmark_reply(SERIAL_CMD_BENCHMARK, rxBuffer + 3, rxBuffer[2], dispatch_cycles);
}

static void handle_serial_cmd_benchmark_event(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	uint32_t delay_ms = BENCHMARK_EVENT_DELAY_MS_DEFAULT;
	if (rxBuffer[2] != BENCHMARK_EVENT_PAYLOAD) {
		return;
	}
	delay_ms = benchmark_read_u32_le(rxBuffer + 7);
	if (delay_ms == 0) {
		delay_ms = BENCHMARK_EVENT_DELAY_MS_DEFAULT;
	}
	taskENTER_CRITICAL();
	benchmark_event_sequence = benchmark_read_u32_le(rxBuffer + 3);
	benchmark_event_due_ms = HAL_GetTick() + delay_ms;
	benchmark_event_transport = 1;
	benchmark_event_pending = 1;
	taskEXIT_CRITICAL();
	benchmark_quiet_arm(delay_ms + BENCHMARK_QUIET_PERIOD_MS);
}

static void handle_serial_cmd_benchmark_hid_event(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	uint64_t dispatch_cycles = ctx->dispatch_cycles;
	uint32_t delay_ms = BENCHMARK_EVENT_DELAY_MS_DEFAULT;
	if (rxBuffer[2] != BENCHMARK_EVENT_PAYLOAD) {
		return;
	}
	delay_ms = benchmark_read_u32_le(rxBuffer + 7);
	if (delay_ms == 0) {
		delay_ms = BENCHMARK_EVENT_DELAY_MS_DEFAULT;
	}
	serial_send_benchmark_reply(SERIAL_CMD_BENCHMARK_HID_EVENT, rxBuffer + 3, rxBuffer[2], dispatch_cycles);
	taskENTER_CRITICAL();
	benchmark_event_sequence = benchmark_read_u32_le(rxBuffer + 3);
	benchmark_event_due_ms = HAL_GetTick() + delay_ms;
	benchmark_event_transport = 2;
	benchmark_event_pending = 1;
	taskEXIT_CRITICAL();
	benchmark_quiet_arm(delay_ms + BENCHMARK_QUIET_PERIOD_MS);
}

static void handle_serial_cmd_heart_beat(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 0){
		return;
	}
	/* A heartbeat ON THE COM PORT comes from the program that owns the port,
	 * and every such host reads the binary FF 01 stream (the CDC IO DLLs; none
	 * of them sends {STAT}); it alone refreshes the hold that selects that
	 * stream. touch_scan_flag outlives the game that set it: closing the port
	 * does not clear it, so a CDC IO DLL started after a direct-mode session
	 * would be fed ASCII touch frames until a reset. A heartbeat over vendor
	 * HID says nothing about who reads the COM port: it leaves the flag and
	 * the port's stream alone. */
	if (ctx->transport == SERIAL_COMMAND_TRANSPORT_CDC) {
		touch_scan_flag = 0u;
		heart_beat_cdc_refresh();
	}
	heart_beat_refresh();
	serial_debug_mode_end_for_game();
	return;
}

static void handle_serial_cmd_to_debug_mode(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	uint8_t requested_mode = SERIAL_DEBUG_STREAM_MODE_FOCUS;
	uint8_t ok = 0u;

	if(rxBuffer[2] == 0u){
		ok = 1u;
	}else if((rxBuffer[2] == 1u) &&
		(rxBuffer[3] <= SERIAL_DEBUG_STREAM_MODE_RAW_34)){
		requested_mode = rxBuffer[3];
		ok = 1u;
	}
	/* Debug mode would freeze what the game reads (see
	 * serial_debug_mode_end_for_game): refused, ok=0 and nothing changes,
	 * while a game session uses the controller. */
	if ((ok != 0u) && (serial_game_session_active(ctx->transport) != 0u)) {
		ok = 0u;
	}

	if (ok != 0u) {
		mai2_hid_raw_debug_reset();
		debug_stream_mode = requested_mode;
		debug_flag = 1;
		if (LED_StateLock() != 0u) {
			(void)LED_SetMode(LED_MODE_DIAGNOSTIC, HAL_GetTick());
			LED_StateUnlock();
		}
	}
	serial_reply_emit(SERIAL_CMD_TO_DEBUG_MODE, &ok, 1u);
	return;
}

static void handle_serial_cmd_set_debug_channel(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	uint8_t p[2] = {0, 0};
	if(rxBuffer[2] != 1){
		p[1] = 0;
	}else if(rxBuffer[3] < 34){
		debug_channel = rxBuffer[3];
		p[0] = debug_channel;
		p[1] = 1;
	}else{
		p[0] = rxBuffer[3];
		p[1] = 0;
	}
	serial_reply_emit(SERIAL_CMD_SET_DEBUG_CHANNEL, p, 2u);
}

static void handle_serial_cmd_exit_debug_mode(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 0u){
		return;
	}

	/* Restores only while debug mode is on. A game session may have ended it
	 * already and taken the button LEDs under host control since; the Hub
	 * does not see that and still sends this when its debug view closes, and
	 * the restore handed the LEDs back to the local mode in the middle of the
	 * game. The reply is ok either way: debug mode is off. */
	serial_debug_mode_end_for_game();
	{
		uint8_t one = 1u;
		serial_reply_emit(SERIAL_CMD_EXIT_DEBUG_MODE, &one, 1u);
	}
}

static void handle_serial_cmd_get_live_state(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	uint8_t cmd_tmp[14] = {0};
	uint8_t cmd_len = 0u;
	input_snapshot_t snapshot;
	if(rxBuffer[2] != 0u){
		return;
	}
	if (input_snapshot_get_latest(&snapshot) == 0u) {
		return;
	}
	(void) serial_reports_build_live_state_frame(SERIAL_CMD_GET_LIVE_STATE,
		&snapshot, cmd_tmp, &cmd_len);
	if(cmd_len != 0u){
		(void) serial_cdc_tx_enqueue_high(cmd_tmp, cmd_len);
	}
}

static void handle_serial_cmd_get_raw_debug_snapshot(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	uint8_t sequence = 0u;
	uint8_t part_index = 0u;

	if ((rxBuffer[2] == 0u) ||
		(rxBuffer[2] > 2u) ||
		(debug_flag == 0u) ||
		(debug_stream_mode != SERIAL_DEBUG_STREAM_MODE_RAW_34)) {
		return;
	}

	sequence = rxBuffer[3];
	if (rxBuffer[2] == 2u) {
		part_index = rxBuffer[4];
	}

	(void) serial_send_raw_debug_snapshot(sequence, part_index);
}

static void handle_serial_cmd_get_board_info(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;
	if(rxBuffer[2] != 0){
		return;
	}
	char board_name[] = "1020-050201";
	uint8_t name_len = strlen(board_name);
	uint8_t version_len = strlen(VERSION);

	uint32_t uid[3];
	uid[0] = HAL_GetUIDw0();
	uid[1] = HAL_GetUIDw1();
	uid[2] = HAL_GetUIDw2();
	uint8_t uid_len = 12;

	serial_frame_builder_t b;

	sfb_begin(&b, SERIAL_CMD_GET_BOARD_INFO);
	sfb_put_u8(&b, version_len);
	sfb_put(&b, VERSION, version_len);
	sfb_put_u8(&b, name_len);
	sfb_put(&b, board_name, name_len);
	sfb_put_u8(&b, uid_len);
	sfb_put(&b, uid, 12u);
	sfb_finish_emit(&b);
}

#if TOUCH_TRACE_ENABLE
/* TOUCH_TRACE (0x2D): FF 2D 02 <op> <checkpoint period> <cs>; op 1 start or
 * refresh the trace lease, 2 the same plus a resync (a new host wants a fresh
 * sync point), 0 stop. Vendor HID only: whoever owns the COM port may be the
 * game. Never replies: Affine_IO scans every vendor IN report for its own
 * frames, and support shows in-band as mode-2 reports on MI_05. It changes
 * nothing a game depends on (heartbeat, debug mode, touch_scan_flag, LEDs,
 * queues). */
static void handle_serial_cmd_touch_trace(const serial_command_context_t *ctx)
{
	const uint8_t *rxBuffer = ctx->data;

	if ((ctx->transport != SERIAL_COMMAND_TRANSPORT_VENDOR_HID) ||
			(rxBuffer[2] < 2u)) {
		return;
	}
	switch (rxBuffer[3]) {
	case 1u:
		touch_trace_lease_refresh(HAL_GetTick(), rxBuffer[4], 0u);
		break;
	case 2u:
		touch_trace_lease_refresh(HAL_GetTick(), rxBuffer[4],
				TOUCH_TRACE_SYNC_RESYNC);
		break;
	case 0u:
		touch_trace_lease_stop();
		break;
	default:
		break;
	}
}
#endif

static const serial_command_entry_t serial_command_table[] = {
	{ SERIAL_CMD_LED, handle_serial_cmd_led },
	{ SERIAL_CMD_LED_BUTTON, handle_serial_cmd_led_button },
	{ SERIAL_CMD_LED_BILLBOARD, handle_serial_cmd_led_billboard },
	{ SERIAL_CMD_LED_PWM, handle_serial_cmd_led_pwm },
	{ SERIAL_CMD_LED_MODE, handle_serial_cmd_led_mode },
	{ SERIAL_CMD_LED_CONFIG, handle_serial_cmd_led_config },
	{ SERIAL_CMD_GET_CAPSENSE_UART_STATS, handle_serial_cmd_get_capsense_uart_stats },
	{ SERIAL_CMD_GET_USB_CDC_STATS, handle_serial_cmd_get_usb_cdc_stats },
	{ SERIAL_CMD_GET_TOUCH_HID_STATS, handle_serial_cmd_get_touch_hid_stats },
	{ SERIAL_CMD_GET_CAPSENSE_DEBUG_STATS, handle_serial_cmd_get_capsense_debug_stats },
	{ SERIAL_CMD_GET_RECOVERY_STATS, handle_serial_cmd_get_recovery_stats },
	{ SERIAL_CMD_GET_CONTROLLER_ROLE, handle_serial_cmd_get_controller_role },
	{ SERIAL_CMD_SET_CONTROLLER_ROLE, handle_serial_cmd_set_controller_role },
	{ SERIAL_CMD_SCAN_START, handle_serial_cmd_scan_start },
	{ SERIAL_CMD_SCAN_STOP, handle_serial_cmd_scan_stop },
	{ SERIAL_CMD_READ_MONO_THRESHOLD, handle_serial_cmd_read_mono_threshold },
	{ SERIAL_CMD_WRITE_MONO_THRESHOLD, handle_serial_cmd_write_mono_threshold },
	{ SERIAL_CMD_READ_TOUCH_SHEET, handle_serial_cmd_read_touch_sheet },
	{ SERIAL_CMD_WRITE_TOUCH_SHEET, handle_serial_cmd_write_touch_sheet },
	{ SERIAL_CMD_READ_DELAY_SETTING, handle_serial_cmd_read_delay_setting },
	{ SERIAL_CMD_WRITE_DELAY_SETTING, handle_serial_cmd_write_delay_setting },
	{ SERIAL_CMD_RESET, handle_serial_cmd_reset },
	{ SERIAL_CMD_JUMP_TO_DFU, handle_serial_cmd_jump_to_dfu },
	{ SERIAL_CMD_JUMP_TO_BOOTLOADER, handle_serial_cmd_jump_to_bootloader },
	{ SERIAL_CMD_BENCHMARK, handle_serial_cmd_benchmark },
	{ SERIAL_CMD_BENCHMARK_EVENT, handle_serial_cmd_benchmark_event },
	{ SERIAL_CMD_BENCHMARK_HID_EVENT, handle_serial_cmd_benchmark_hid_event },
	{ SERIAL_CMD_HEART_BEAT, handle_serial_cmd_heart_beat },
	{ SERIAL_CMD_TO_DEBUG_MODE, handle_serial_cmd_to_debug_mode },
	{ SERIAL_CMD_SET_DEBUG_CHANNEL, handle_serial_cmd_set_debug_channel },
	{ SERIAL_CMD_EXIT_DEBUG_MODE, handle_serial_cmd_exit_debug_mode },
	{ SERIAL_CMD_GET_LIVE_STATE, handle_serial_cmd_get_live_state },
	{ SERIAL_CMD_GET_RAW_DEBUG_SNAPSHOT, handle_serial_cmd_get_raw_debug_snapshot },
	{ SERIAL_CMD_GET_BOARD_INFO, handle_serial_cmd_get_board_info },
#if TOUCH_TRACE_ENABLE
	{ SERIAL_CMD_TOUCH_TRACE, handle_serial_cmd_touch_trace },
#endif
};

void serial_commands_process_frame(const serial_frame_t *frame,
		uint64_t dispatch_cycles)
{
	serial_command_context_t ctx;

	if ((frame == NULL) || (frame->len < 4u) ||
			(serial_protocol_frame_valid(frame->data, frame->len) == 0u)) {
		return;
	}

	ctx.data = frame->data;
	ctx.len = frame->len;
	ctx.transport = frame->transport;
	ctx.dispatch_cycles = dispatch_cycles;
	/* Every reply the handler emits goes back on this transport. */
	serial_reply_transport_set(frame->transport);

	for (uint8_t i = 0u; i < (uint8_t)(sizeof(serial_command_table) /
			sizeof(serial_command_table[0])); i++) {
		if (serial_command_table[i].command == frame->data[1]) {
			serial_command_table[i].handler(&ctx);
			return;
		}
	}
}

void serial_commands_process_legacy_ascii(const uint8_t *rxBuffer,
		uint8_t rxLen)
{
	char cmd_tmp[6] = "(RSET)";

	/* Legacy maimai command acks must echo back on the CDC serial port - the game
	 * reads the reply there. Use usb_reporter_cdc_enqueue_high (-> CDC IN), NOT
	 * serial_cdc_tx_enqueue_high, which routes by the transport of the binary
	 * command being dispatched (v1.3.0..v1.4.1 sent these echoes to Vendor HID). */
	if ((rxBuffer == NULL) || (rxLen != 6u) || (rxBuffer[0] != 0x7Bu)) {
		return;
	}

	/* {STAT}, {HALT} and {RSET} are a game at work on the port: they also end
	 * debug mode (serial_debug_mode_end_for_game). */
	switch (rxBuffer[1]) {
	case 0x53:
		touch_scan_flag = 1u;
		serial_debug_mode_end_for_game();
		break;
	case 0x48:
		touch_scan_flag = 0u;
		serial_debug_mode_end_for_game();
		break;
	case 0x52:
		touch_scan_flag = 0u;
		if (rxBuffer[3] == 0x45u) {
			serial_debug_mode_end_for_game();
			break;
		} else if (rxBuffer[3] == 0x72u) {
			player = 2u;
			memcpy(cmd_tmp + 1, rxBuffer + 1, 4);
		} else if (rxBuffer[3] == 0x6bu) {
			player = 2u;
			memcpy(cmd_tmp + 1, rxBuffer + 1, 4);
		}
		(void)usb_reporter_cdc_enqueue_high((uint8_t *)cmd_tmp, 6u);
		break;
	case 0x4c:
		touch_scan_flag = 0u;
		player = 1u;
		if (rxBuffer[3] == 0x72u) {
			memcpy(cmd_tmp + 1, rxBuffer + 1, 4);
		} else if (rxBuffer[3] == 0x6bu) {
			memcpy(cmd_tmp + 1, rxBuffer + 1, 4);
		}
		(void)usb_reporter_cdc_enqueue_high((uint8_t *)cmd_tmp, 6u);
		break;
	default:
		break;
	}
}
