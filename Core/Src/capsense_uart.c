/*
 * capsense_uart.c
 *
 * PSoC capsense UART frame receive, parse, link-state, and statistics handling.
 */

#include "capsense_internal.h"
#include "capsense_sim.h"
#include "usart.h"
#include "cmsis_os.h"
#include "serial_checksum.h"
#include "critical_section.h"
#include "touch_trace.h"
#include "string.h"

extern DMA_HandleTypeDef hdma_uart4_rx;

#if TOUCH_TRACE_ENABLE
/* Microsecond receive time of the last accepted frame (UART4 ISR, or the
 * simulator), and what the task took with the frame: latched under the take
 * lock, so a frame the ISR accepts after the take cannot mix into them. */
volatile uint32_t capsense_last_frame_us = 0u;
uint32_t capsense_published_frame_us = 0u;
uint32_t capsense_published_isr_count = 0u;
uint8_t capsense_published_frame_sim = 0u;
#endif

static bool capsense_data_proc(uint8_t *uart_dma_buffer);
static bool capsense_data_proc_legacy(uint8_t *uart_dma_buffer);

static uint8_t capsense_uart_stream_buffer[CAPSENSE_UART_STREAM_BUFFER_SIZE];
static uint16_t capsense_uart_stream_head = 0;
static uint16_t capsense_uart_stream_tail = 0;

static uint16_t capsense_uart_stream_count(void)
{
	if (capsense_uart_stream_head >= capsense_uart_stream_tail) {
		return (uint16_t) (capsense_uart_stream_head - capsense_uart_stream_tail);
	}

	return (uint16_t) (CAPSENSE_UART_STREAM_BUFFER_SIZE -
			(capsense_uart_stream_tail - capsense_uart_stream_head));
}

static uint16_t capsense_uart_stream_free(void)
{
	return (uint16_t) ((CAPSENSE_UART_STREAM_BUFFER_SIZE - 1u) -
			capsense_uart_stream_count());
}

static uint8_t capsense_uart_stream_peek(uint16_t offset)
{
	uint16_t index = (uint16_t) (capsense_uart_stream_tail + offset);

	if (index >= CAPSENSE_UART_STREAM_BUFFER_SIZE) {
		index = (uint16_t) (index - CAPSENSE_UART_STREAM_BUFFER_SIZE);
	}

	return capsense_uart_stream_buffer[index];
}

static void capsense_uart_stream_drop(uint16_t count)
{
	capsense_uart_stream_tail = (uint16_t) (capsense_uart_stream_tail + count);
	if (capsense_uart_stream_tail >= CAPSENSE_UART_STREAM_BUFFER_SIZE) {
		capsense_uart_stream_tail = (uint16_t) (capsense_uart_stream_tail %
				CAPSENSE_UART_STREAM_BUFFER_SIZE);
	}
}

static void capsense_uart_stream_copy(uint8_t *dst, uint16_t count)
{
	for (uint16_t i = 0; i < count; i++) {
		dst[i] = capsense_uart_stream_peek(i);
	}
}

static uint8_t capsense_uart_frame_is_empty(const uint8_t *frame)
{
	for (uint8_t i = 0; i < (CAPSENSE_UART_FRAME_SIZE - 1u); i++) {
		if (frame[i] != 0u) {
			return 0u;
		}
	}

	return 1u;
}

static uint8_t capsense_accept_packet(const uint8_t *data, uint8_t lock_protocol, uint8_t rolling_checksum)
{
	memcpy(&capsense_rx_touch.data[0], data + 1, 68);
	capsense_protocol2_confirm_count = 0u;
	if(lock_protocol){
		capsense_protocol_version = 1;
	}
	if (rolling_checksum) {
		capsense_uart_stats.rolling_checksum_accept_count++;
	} else {
		capsense_uart_stats.checksum_accept_count++;
	}
	capsense_last_real_frame_tick = HAL_GetTick();
	capsense_last_good_frame_tick = capsense_last_real_frame_tick;
#if TOUCH_TRACE_ENABLE
	capsense_last_frame_us = touch_trace_now_us();
#endif
	capsense_frame_counter++;
	capsense_data_ready = 1;
	return 1;
}

static uint8_t capsense_accept_legacy_packet(const uint8_t *data, uint8_t payload_offset)
{
	memcpy(&capsense_rx_touch.data[0], data + payload_offset, 68);
	if(capsense_protocol_version == 0){
		if (capsense_protocol2_confirm_count < 0xFFu) {
			capsense_protocol2_confirm_count++;
		}
		if (capsense_protocol2_confirm_count >= 2u) {
			capsense_protocol_version = 2;
		}
	}
	capsense_uart_stats.legacy_accept_count++;
	capsense_legacy_payload_offset = payload_offset;
	capsense_protocol1_confirm_count = 0;
	capsense_last_real_frame_tick = HAL_GetTick();
	capsense_last_good_frame_tick = capsense_last_real_frame_tick;
#if TOUCH_TRACE_ENABLE
	capsense_last_frame_us = touch_trace_now_us();
#endif
	capsense_frame_counter++;
	capsense_data_ready = 1;
	return 1;
}

static uint8_t capsense_score_legacy_payload(const uint8_t *data, uint8_t payload_offset)
{
	uint8_t low_nibble_zero_count = 0;
	uint8_t non_zero_count = 0;

	for (uint8_t i = 0; i < CAPSENSE_CHANNEL_COUNT; i++) {
		uint16_t raw = (uint16_t) data[payload_offset + (i * 2)] |
				((uint16_t) data[payload_offset + (i * 2) + 1] << 8);

		if ((raw & 0x000Fu) == 0u) {
			low_nibble_zero_count++;
		}
		if (raw != 0u) {
			non_zero_count++;
		}
	}

	if (non_zero_count < 24u) {
		return 0;
	}

	return low_nibble_zero_count;
}

static uint8_t capsense_legacy_payload_plausible(const uint8_t *data,
		uint8_t payload_offset)
{
	uint8_t non_zero_count = 0u;

	for (uint8_t i = 0u; i < CAPSENSE_CHANNEL_COUNT; i++) {
		uint16_t raw = (uint16_t)data[payload_offset + (i * 2u)] |
				((uint16_t)data[payload_offset + (i * 2u) + 1u] << 8);
		if (raw != 0u) {
			non_zero_count++;
		}
	}

	return (uint8_t)(non_zero_count >= 24u);
}

static uint8_t capsense_detect_legacy_payload_offset(const uint8_t *data)
{
	uint8_t score_offset_2 = capsense_score_legacy_payload(data, 2);
	uint8_t score_offset_1 = capsense_score_legacy_payload(data, 1);

	if (score_offset_2 >= score_offset_1) {
		if (score_offset_2 >= 24u) {
			return 2;
		}
	} else {
		if (score_offset_1 >= 24u) {
			return 1;
		}
	}
	/* Some legacy sensors do not preserve the low-nibble alignment strongly
	 * enough for the score threshold. Keep the committed offset-2 layout when
	 * its payload is otherwise populated, but never accept an empty/corrupt
	 * 00 00 frame on header alone. Protocol lock still requires two frames. */
	if (capsense_legacy_payload_plausible(data, 2u) != 0u) {
		return 2u;
	}
	if (capsense_legacy_payload_plausible(data, 1u) != 0u) {
		return 1u;
	}

	/* A 00 00 prefix alone is ambiguous with a checksum-v1 frame whose first
	 * channel low byte is zero. Do not accept an unscored frame as legacy. */
	return 0u;
}

void capsense_uart_stream_reset(void)
{
	capsense_uart_stream_head = 0;
	capsense_uart_stream_tail = 0;
}

#if CAPSENSE_UART_PROTOCOL_HINT == 0
#define CAPSENSE_CHECKSUM_FORM_PLAIN 0x01u
#define CAPSENSE_CHECKSUM_FORM_ROLLING 0x02u

/* Tie-break for a frame that is valid in both layouts; the argument is next to
 * CAPSENSE_AMBIGUOUS_CHECKSUM_LOCK_FRAMES. Runs in the UART4 RX ISR. */
static uint8_t capsense_resolve_ambiguous_frame(const uint8_t *frame, uint8_t sum,
		uint8_t forms)
{
	uint8_t streak = capsense_ambiguous_streak;

	if ((streak == 0u) || ((capsense_ambiguous_forms & forms) == 0u)) {
		/* A checksum sensor keeps one form for its whole life. A legacy stream
		 * whose byte 69 holds still can only keep colliding with a new sum by
		 * flipping between the plain form (sum == byte 69) and the rolling form
		 * (sum == 0), e.g. one channel toggling between two values. Restart on a
		 * flip so such a stream never gets past 2. */
		capsense_ambiguous_forms = forms;
		/* Nothing older yet: the second frame only has to differ from this one. */
		capsense_ambiguous_prev_sum = sum;
		capsense_ambiguous_prev_byte69 = frame[69];
		streak = 1u;
	} else {
		/* Within a run capsense_checksum_last is byte 69 of the previous frame. */
		uint8_t byte69_moved = (uint8_t)(frame[69] != capsense_checksum_last);

		capsense_ambiguous_forms &= forms;
		/* An identical repeat is not independent evidence: it neither counts
		 * nor ends the run. Nor is a return to the value before the last one: a
		 * legacy stream whose last channel dithers 1 LSB across a byte boundary
		 * (0xB000 <-> 0xAFFF) moves byte 69 and the sum together, so BOTH states
		 * collide in the plain form and alternate for ever. In the rolling form
		 * the same carry yields sums 0, 0xFF and 1 (the byte 69 differences), a
		 * third distinct sum every time, yet byte 69 only has its two values.
		 * Count a frame only if its sum AND its byte 69 each differ from their
		 * last two distinct values; such streams never get past 2. */
		if ((sum != capsense_ambiguous_last_sum) &&
				(sum != capsense_ambiguous_prev_sum) &&
				(byte69_moved != 0u) &&
				(frame[69] != capsense_ambiguous_prev_byte69)) {
			streak++;
		}
		if (sum != capsense_ambiguous_last_sum) {
			capsense_ambiguous_prev_sum = capsense_ambiguous_last_sum;
		}
		if (byte69_moved != 0u) {
			capsense_ambiguous_prev_byte69 = capsense_checksum_last;
		}
	}
	capsense_ambiguous_last_sum = sum;
	/* Keep tracking rolling checksum continuity while undecided. */
	capsense_checksum_last = frame[69];
	capsense_protocol1_confirm_count = 0u;
	capsense_protocol2_confirm_count = 0u;

	if (streak < CAPSENSE_AMBIGUOUS_CHECKSUM_LOCK_FRAMES) {
		capsense_ambiguous_streak = streak;
		capsense_uart_stats.ambiguous_frame_count++;
		return 2u;
	}

	/* Same bookkeeping as capsense_data_proc() on a locked link, including its
	 * plain-before-rolling precedence, so the next frame is accepted normally. */
	capsense_ambiguous_streak = 0u;
	return capsense_accept_packet(frame, 1u,
			(uint8_t)((forms & CAPSENSE_CHECKSUM_FORM_PLAIN) == 0u));
}
#endif

/* Return 2 for a framed but ambiguous packet: consume it without publishing
 * misaligned sensor values or treating a healthy idle stream as UART errors. */
static uint8_t capsense_process_frame(uint8_t *frame)
{
	if (capsense_protocol_version != 0u) {
		return (uint8_t)(capsense_data_proc(frame) || capsense_data_proc_legacy(frame));
	}
#if CAPSENSE_UART_PROTOCOL_HINT == 1
	return (uint8_t)capsense_data_proc(frame);
#elif CAPSENSE_UART_PROTOCOL_HINT == 2
	return (uint8_t)capsense_data_proc_legacy(frame);
#else
	uint8_t sum = serial_checksum_sum(frame, 69u);
	uint8_t forms = 0u;
	uint8_t legacy_offset = (frame[1] == 0u) ?
			capsense_detect_legacy_payload_offset(frame) : 0u;

	if (sum == frame[69]) {
		forms |= CAPSENSE_CHECKSUM_FORM_PLAIN;
	}
	if ((uint8_t)(capsense_checksum_last + sum) == frame[69]) {
		forms |= CAPSENSE_CHECKSUM_FORM_ROLLING;
	}

	if ((forms != 0u) && (legacy_offset != 0u)) {
		/* Do not lock either protocol or publish either payload on a collision
		 * alone; only a run of changing collisions resolves it. */
		return capsense_resolve_ambiguous_frame(frame, sum, forms);
	}
	/* Any unambiguous outcome, accept or parse failure, ends the run: the
	 * tie-break only speaks for a stream that offers nothing else. */
	capsense_ambiguous_streak = 0u;
	/* Known limit: a ROLLING checksum sensor whose frames are also legacy-
	 * plausible fails both forms as soon as the accumulator misses one frame
	 * while undecided (mid-stream join, or a single corrupted or dropped frame)
	 * and locks legacy after two such frames: misaligned output, no checksum
	 * left to fail, no self-recovery. Adopting byte 69 as the accumulator on the
	 * legacy accept below would cure that, but byte 69 of a legacy frame is
	 * payload: a legacy idle frame whose sum is 0 then "continues" a rolling sum
	 * that added nothing, enters the tie-break and no longer locks legacy within
	 * its two frames (touch case 13). Deliberately left as it is. */
	return (uint8_t)(capsense_data_proc(frame) || capsense_data_proc_legacy(frame));
#endif
}

void capsense_uart_stream_feed(const uint8_t *data, uint16_t len,
		uint16_t *accepted_frames_out, uint16_t *rejected_frames_out)
{
	uint16_t accepted_frames = 0;
	uint16_t rejected_frames = 0;
	uint8_t frame[CAPSENSE_UART_FRAME_SIZE];

	if (accepted_frames_out != NULL) {
		*accepted_frames_out = 0;
	}
	if (rejected_frames_out != NULL) {
		*rejected_frames_out = 0;
	}
	if ((data == NULL) || (len == 0u)) {
		return;
	}

	for (uint16_t i = 0; i < len; i++) {
		if (capsense_uart_stream_free() == 0u) {
			capsense_uart_stream_drop(1u);
			rejected_frames++;
			capsense_uart_stats_note_parse_fail();
		}

		capsense_uart_stream_buffer[capsense_uart_stream_head] = data[i];
		capsense_uart_stream_head = (uint16_t) (capsense_uart_stream_head + 1u);
		if (capsense_uart_stream_head >= CAPSENSE_UART_STREAM_BUFFER_SIZE) {
			capsense_uart_stream_head = 0u;
		}
	}

	while (capsense_uart_stream_count() >= CAPSENSE_UART_FRAME_SIZE) {
		uint8_t packet_ok;

		if (capsense_uart_stream_peek(0u) != 0u) {
			capsense_uart_stream_drop(1u);
			continue;
		}

		capsense_uart_stream_copy(frame, CAPSENSE_UART_FRAME_SIZE);

		if (capsense_uart_frame_is_empty(frame)) {
			capsense_uart_stats_note_empty_packet();
			capsense_uart_stream_drop(CAPSENSE_UART_FRAME_SIZE);
			continue;
		}

		packet_ok = capsense_process_frame(frame);

		if (packet_ok != 0u) {
			if (packet_ok == 1u) {
				accepted_frames++;
			}
			capsense_uart_stream_drop(CAPSENSE_UART_FRAME_SIZE);
		} else {
			rejected_frames++;
			if (capsense_protocol_version == 0u) {
				capsense_protocol2_confirm_count = 0u;
			}
			capsense_uart_stats_note_parse_fail();
			capsense_uart_stream_drop(1u);
		}
	}

	if (accepted_frames_out != NULL) {
		*accepted_frames_out = accepted_frames;
	}
	if (rejected_frames_out != NULL) {
		*rejected_frames_out = rejected_frames;
	}
}

#define CAPSENSE_CONSECUTIVE_FAILURE_RESET_THRESHOLD 8u
#define CAPSENSE_RESET_COOLDOWN_MS 500u

static uint8_t capsense_rx_failure_count = 0;
static uint32_t capsense_last_reset_tick = 0;

static void capsense_uart_note_rx_failure(void)
{
    uint32_t now = HAL_GetTick();

    if (capsense_rx_failure_count < 0xFFu) {
        capsense_rx_failure_count++;
    }
    capsense_uart_stats_set_failure_streak(capsense_rx_failure_count);

    if (capsense_rx_failure_count < CAPSENSE_CONSECUTIVE_FAILURE_RESET_THRESHOLD) {
        return;
    }

    if ((uint32_t)(now - capsense_last_reset_tick) < CAPSENSE_RESET_COOLDOWN_MS) {
        return;
    }

    capsense_last_reset_tick = now;
    capsense_rx_failure_count = 0;
    capsense_uart_stats_note_auto_reset();
    capsense_uart_stats_set_failure_streak(capsense_rx_failure_count);
    capsense_request_link_reset();
}

void capsense_uart_on_rx_result(uint16_t accepted_frames, uint16_t rejected_frames)
{
    if (accepted_frames > 0u) {
        capsense_rx_failure_count = 0;
        capsense_uart_stats_set_failure_streak(capsense_rx_failure_count);
    } else if (rejected_frames > 0u) {
        capsense_uart_note_rx_failure();
    }
}

void capsense_uart_on_error(void)
{
    capsense_uart_stats_note_uart_error();
    capsense_uart_note_rx_failure();
}

static bool capsense_data_proc(uint8_t *uart_dma_buffer){
	uint8_t strict_checksum;
	uint8_t rolling_checksum;

	if((capsense_protocol_version != 0) && (capsense_protocol_version != 1)){
		return false;
	}
	if(uart_dma_buffer[0] == 0){
		strict_checksum = serial_checksum_sum(uart_dma_buffer, 69u);
		if(strict_checksum == uart_dma_buffer[69]){
			capsense_checksum_last = uart_dma_buffer[69];
			if (capsense_protocol_version == 1) {
				capsense_protocol1_confirm_count = 0;
				return capsense_accept_packet(uart_dma_buffer, 1, 0);
			}
			if (capsense_protocol1_confirm_count < 0xFFu) {
				capsense_protocol1_confirm_count++;
			}
			return capsense_accept_packet(uart_dma_buffer,
					capsense_protocol1_confirm_count >= 2u ? 1u : 0u, 0);
		}

		/* Compatibility path for older PSoC firmware that accumulates checksum
		 * across frames instead of resetting it each packet.
		 */
		rolling_checksum = capsense_checksum_last + strict_checksum;
		if(rolling_checksum == uart_dma_buffer[69]){
			capsense_checksum_last = uart_dma_buffer[69];
			if (capsense_protocol_version == 1) {
				capsense_protocol1_confirm_count = 0;
				return capsense_accept_packet(uart_dma_buffer, 1, 1);
			}
			if (capsense_protocol1_confirm_count < 0xFFu) {
				capsense_protocol1_confirm_count++;
			}
			return capsense_accept_packet(uart_dma_buffer,
					capsense_protocol1_confirm_count >= 2u ? 1u : 0u, 1);
		}
    }
	capsense_protocol1_confirm_count = 0;
    return false;
}

static bool capsense_data_proc_legacy(uint8_t *uart_dma_buffer){
	uint8_t payload_offset;
	uint8_t payload_score;

	if((capsense_protocol_version != 0) && (capsense_protocol_version != 2)){
		return false;
	}
    if((uart_dma_buffer[0] == 0 ) && (uart_dma_buffer[1] == 0)){
		payload_offset = capsense_legacy_payload_offset;
		if ((payload_offset != 1u) && (payload_offset != 2u)) {
			payload_offset = capsense_detect_legacy_payload_offset(uart_dma_buffer);
		} else {
			payload_score = capsense_score_legacy_payload(uart_dma_buffer, payload_offset);
			if (payload_score < 16u) {
				payload_offset = capsense_detect_legacy_payload_offset(uart_dma_buffer);
			}
		}
		if (payload_offset == 0u) {
			return false;
		}
		return capsense_accept_legacy_packet(uart_dma_buffer, payload_offset);
    }
    return false;
}

uint8_t capsense_take_latest_snapshot(void)
{
	uint8_t snapshot_ready = 0;
	uint32_t primask;
	capsense_sim_context_t sim_context = {
		.rx_touch = &capsense_rx_touch,
		.data_ready = &capsense_data_ready,
		.last_good_frame_tick = &capsense_last_good_frame_tick,
		.frame_counter = &capsense_frame_counter,
		.last_real_frame_tick = capsense_last_real_frame_tick,
		.protocol_version = &capsense_protocol_version,
		.uart_stats = &capsense_uart_stats,
		.logical_to_channel = Flash.touch_sheet,
#if TOUCH_TRACE_ENABLE
		.last_frame_us = &capsense_last_frame_us,
		.now_us = touch_trace_now_us(),
#endif
	};

	capsense_sim_maybe_generate(&sim_context, HAL_GetTick());

	primask = critical_section_enter();
	if (capsense_data_ready) {
#if CAPSENSE_UART_PROTOCOL_HINT == 0
		/* Until auto detection locks, a frame is only provisionally parsed: a
		 * checksum-failed frame starting 00 00 is taken once as legacy, i.e.
		 * misaligned for a checksum sensor. Handing that to capsense_check()
		 * seeds the zero baselines from garbage, and the rise-gated baselines
		 * then hold zones touched until a link reset. Drop it here, under the
		 * same lock as the ISR's lock decision; the frame that locks the protocol
		 * is published as usual. Known-protocol builds parse one layout only, so
		 * their first frame is already aligned and stays published. */
		if (capsense_protocol_version != 0u)
#endif
		{
			memcpy(&Touch, &capsense_rx_touch, sizeof(Touch));
#if TOUCH_TRACE_ENABLE
			capsense_published_frame_us = capsense_last_frame_us;
			capsense_published_isr_count = capsense_frame_counter;
			/* Only a UART accept moves the real-frame tick along with the
			 * good-frame tick; the simulator moves the good one alone. */
			capsense_published_frame_sim = (uint8_t)(capsense_last_good_frame_tick !=
					capsense_last_real_frame_tick);
#endif
			snapshot_ready = 1;
		}
		capsense_data_ready = 0;
	}
	critical_section_exit(primask);

	return snapshot_ready;
}


uint8_t capsense_restart_uart4_rx(void)
{
	HAL_StatusTypeDef status;

	(void) HAL_UART_DMAStop(&huart4);
	__HAL_UART_CLEAR_IT(&huart4,
			UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
	status = HAL_UARTEx_ReceiveToIdle_DMA(&huart4, uart_dma_buffer, 128);
	if (status != HAL_OK) {
		capsense_uart_stats_note_uart_error();
		return 0u;
	}
	__HAL_DMA_DISABLE_IT(&hdma_uart4_rx, DMA_IT_HT);
	return 1u;
}

void capsense_uart_stats_get(capsense_uart_stats_t *stats_out)
{
	uint32_t primask;

	if (stats_out == NULL) {
		return;
	}

	/* Snapshot consistently: the UART4 RX ISR increments these counters, so an
	 * unguarded whole-struct copy could mix pre/post-increment fields. */
	primask = critical_section_enter();
	*stats_out = capsense_uart_stats;
	stats_out->protocol_version = capsense_protocol_version;
	stats_out->legacy_payload_offset = capsense_legacy_payload_offset;
	critical_section_exit(primask);
}

void capsense_uart_stats_reset(void)
{
	/* Guard against the UART4 RX ISR that increments these counters (same race the
	 * getter guards). Also clear the live consecutive-failure counter: the reported
	 * streak is derived from this static, not from the struct, so without this a
	 * "reset stats" would leave the streak able to snap back on the next failure. */
	uint32_t primask = critical_section_enter();
	memset(&capsense_uart_stats, 0, sizeof(capsense_uart_stats));
	capsense_uart_stats.protocol_version = capsense_protocol_version;
	capsense_uart_stats.legacy_payload_offset = capsense_legacy_payload_offset;
	capsense_rx_failure_count = 0u;
	critical_section_exit(primask);
}

void capsense_uart_stats_note_empty_packet(void)
{
	capsense_uart_stats.empty_packet_count++;
}

void capsense_uart_stats_note_parse_fail(void)
{
	capsense_uart_stats.parse_fail_count++;
	capsense_last_error_tick = HAL_GetTick();
}

void capsense_uart_stats_note_uart_error(void)
{
	capsense_uart_stats.uart_error_count++;
	capsense_last_error_tick = HAL_GetTick();
}

void capsense_uart_stats_note_auto_reset(void)
{
	capsense_uart_stats.auto_reset_count++;
	capsense_last_error_tick = HAL_GetTick();
}

void capsense_uart_stats_set_failure_streak(uint8_t streak)
{
	capsense_uart_stats.rx_failure_streak = streak;
	capsense_uart_stats.protocol_version = capsense_protocol_version;
	capsense_uart_stats.legacy_payload_offset = capsense_legacy_payload_offset;
}

void capsense_link_state_get(uint32_t *last_good_tick_out, uint32_t *last_error_tick_out, uint8_t *protocol_version_out)
{
	if (last_good_tick_out != NULL) {
		*last_good_tick_out = capsense_last_good_frame_tick;
	}
	if (last_error_tick_out != NULL) {
		*last_error_tick_out = capsense_last_error_tick;
	}
	if (protocol_version_out != NULL) {
		*protocol_version_out = capsense_protocol_version;
	}
}

void capsense_request_link_reset(void)
{
	capsense_reset_pending = 1;
}

void capsense_service_pending_reset(void)
{
	uint32_t primask;

	if (capsense_reset_pending == 0u) {
		return;
	}

	primask = critical_section_enter();
	if (capsense_reset_pending != 0u) {
		capsense_reset_pending = 0;
	}
	critical_section_exit(primask);

	/* Serialize this non-reentrant DMAStop + ReceiveToIdle sequence against the UART4
	 * RX-event/error and RX-DMA (DMA2_Channel1) ISRs, which re-arm the same huart4
	 * handle. Mask at the NVIC (not PRIMASK) so the RTOS SysTick/scheduler and any
	 * blocking HAL poll stay live during the sequence. Clear any stale pending edge
	 * that latched while masked before re-enabling, so it cannot re-arm on top of the
	 * freshly-started receive. */
	HAL_NVIC_DisableIRQ(UART4_IRQn);
	HAL_NVIC_DisableIRQ(DMA2_Channel1_IRQn);

	(void) HAL_UART_DMAStop(&huart4);
	capsense_on_boot_button();
	if (capsense_restart_uart4_rx() == 0u) {
		capsense_request_link_reset();
	}

	HAL_NVIC_ClearPendingIRQ(UART4_IRQn);
	HAL_NVIC_ClearPendingIRQ(DMA2_Channel1_IRQn);
	HAL_NVIC_EnableIRQ(UART4_IRQn);
	HAL_NVIC_EnableIRQ(DMA2_Channel1_IRQn);
}
