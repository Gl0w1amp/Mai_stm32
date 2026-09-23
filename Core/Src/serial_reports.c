/*
 * serial_reports.c
 *
 * Shared serial/CDC report encoders.
 */

#include "serial_reports.h"

#include "serial_protocol.h"
#include "serial_checksum.h"
#include "critical_section.h"
#include "capsense.h"
#include "benchmark.h"
#include "usb_reporter.h"
#include "usbd_hid_custom_if.h"
#include "main.h"
#include <string.h>

#define RAW_DEBUG_SNAPSHOT_PARTS 2u
#define RAW_DEBUG_SNAPSHOT_VALUES_PER_PART (CAPSENSE_CHANNEL_COUNT / RAW_DEBUG_SNAPSHOT_PARTS)
_Static_assert((CAPSENSE_CHANNEL_COUNT % RAW_DEBUG_SNAPSHOT_PARTS) == 0u,
		"raw-debug parts must evenly divide the channel count");

void sfb_begin(serial_frame_builder_t *b, uint8_t command)
{
	b->buf[0] = 0xffu;
	b->buf[1] = command;
	b->buf[2] = 0u;
	b->idx = 3u;
	b->overflow = 0u;
}

void sfb_put(serial_frame_builder_t *b, const void *src, uint8_t n)
{
	if ((uint16_t)(b->idx + n) > (uint16_t)(SERIAL_FRAME_BUILDER_CAP - 1u)) {
		b->overflow = 1u;
		return;
	}
	memcpy(&b->buf[b->idx], src, n);
	b->idx = (uint8_t)(b->idx + n);
}

void sfb_put_u8(serial_frame_builder_t *b, uint8_t v)
{
	if (b->idx > (uint8_t)(SERIAL_FRAME_BUILDER_CAP - 2u)) {
		b->overflow = 1u;
		return;
	}
	b->buf[b->idx] = v;
	b->idx++;
}

void sfb_finish_emit(serial_frame_builder_t *b)
{
	if (b->overflow != 0u) {
		/* A field exceeded SERIAL_FRAME_BUILDER_CAP. Refuse to emit a truncated,
		 * self-consistent-but-missing-fields frame; this is a programming error
		 * (a reply outgrew the builder - raise SERIAL_FRAME_BUILDER_CAP). */
		return;
	}
	b->buf[2] = (uint8_t)(b->idx - 3u);
	b->buf[b->idx] = serial_checksum_sum(b->buf, b->idx);
	(void) serial_cdc_tx_enqueue_high(b->buf, (uint16_t)(b->idx + 1u));
}

uint8_t serial_stats_reset_guard(const uint8_t *rx, void (*reset_fn)(void))
{
	if ((rx[2] > 1u) || ((rx[2] == 1u) && (rx[3] != 1u))) {
		return 0u;
	}
	if ((rx[2] == 1u) && (rx[3] == 1u)) {
		reset_fn();
	}
	return 1u;
}

uint8_t serial_reports_build_live_state_frame(uint8_t command,
		const input_snapshot_t *snapshot, uint8_t *buf, uint8_t *len_out)
{
	uint8_t idx = 0u;

	if ((snapshot == NULL) || (buf == NULL) || (len_out == NULL)) {
		return 0u;
	}

	buf[idx++] = 0xFFu;
	buf[idx++] = command;
	buf[idx++] = 0x0Au;
	buf[idx++] = snapshot->button_bits[0] & 0x0Fu;
	buf[idx++] = snapshot->button_bits[0] & 0xF0u;
	buf[idx++] = snapshot->button_bits[1];

	for (uint8_t group = 0u; group < 7u; group++) {
		uint8_t packed = 0u;
		for (uint8_t bit = 0u; bit < 5u; bit++) {
			uint8_t touch_index = (uint8_t)(group * 5u + bit);
			if (touch_index >= INPUT_SNAPSHOT_TOUCH_CHANNEL_COUNT) {
				break;
			}
			if ((snapshot->touch_bits[touch_index / 8u] &
					(uint8_t)(1u << (touch_index % 8u))) != 0u) {
				packed |= (uint8_t)(1u << bit);
			}
		}
		buf[idx++] = packed;
	}

	buf[idx] = serial_checksum_sum(buf, idx);
	*len_out = (uint8_t)(idx + 1u);
	return 1u;
}

uint8_t serial_reports_build_touch_scan_frame(const input_snapshot_t *snapshot,
		uint8_t *buf, uint8_t *len_out)
{
	uint8_t live_state[14] = {0};
	uint8_t live_state_len = 0u;

	if ((buf == NULL) || (len_out == NULL)) {
		return 0u;
	}

	if (serial_reports_build_live_state_frame(0x01u, snapshot,
			live_state, &live_state_len) == 0u) {
		return 0u;
	}
	if (live_state_len != sizeof(live_state)) {
		return 0u;
	}

	memset(buf, 0, 9u);
	buf[0] = 0x28u;
	memcpy(&buf[1], &live_state[6], 7u);
	buf[8] = 0x29u;
	*len_out = 9u;
	return 1u;
}

/* Build + enqueue a standard reply frame {0xff,command,len,payload...,checksum}. */
void serial_reply_emit(uint8_t command, const uint8_t *payload, uint8_t payload_len)
{
	uint8_t cmd_tmp[64];
	if (payload_len > (uint8_t)(sizeof(cmd_tmp) - 4u)) { return; }
	cmd_tmp[0] = 0xffu;
	cmd_tmp[1] = command;
	cmd_tmp[2] = payload_len;
	if ((payload != NULL) && (payload_len != 0u)) { memcpy(&cmd_tmp[3], payload, payload_len); }
	cmd_tmp[3u + payload_len] = serial_checksum_sum(cmd_tmp, (uint8_t)(3u + payload_len));
	(void) serial_cdc_tx_enqueue_high(cmd_tmp, (uint16_t)(3u + payload_len + 1u));
}

void serial_send_simple_status(uint8_t command, uint8_t ok)
{
	serial_reply_emit(command, &ok, 1u);
}

uint8_t serial_send_raw_debug_snapshot(uint8_t sequence, uint8_t part_index)
{
	uint8_t cmd_tmp[1u + 1u + 1u + 1u + 1u + 1u +
			(RAW_DEBUG_SNAPSHOT_VALUES_PER_PART * 2u) + 1u] = {0};
	uint8_t idx = 0u;
	uint8_t first_channel = (uint8_t) (part_index * RAW_DEBUG_SNAPSHOT_VALUES_PER_PART);
	uint16_t raw_values[RAW_DEBUG_SNAPSHOT_VALUES_PER_PART];
	uint32_t primask;

	if (part_index >= RAW_DEBUG_SNAPSHOT_PARTS) {
		return 0u;
	}

	/* Snapshot this part's raw channels atomically with respect to the Touch_Task
	 * writer, which rewrites the whole Touch packet under the same critical section
	 * (capsense_take_latest_snapshot). Reading the global channel_raw[] directly in
	 * the loop below could otherwise tear the frame mid-update. */
	primask = critical_section_enter();
	for (uint8_t i = 0u; i < RAW_DEBUG_SNAPSHOT_VALUES_PER_PART; i++) {
		raw_values[i] = Touch.channel_raw[first_channel + i];
	}
	critical_section_exit(primask);

	cmd_tmp[idx++] = 0xFFu;
	cmd_tmp[idx++] = SERIAL_CMD_GET_RAW_DEBUG_SNAPSHOT;
	cmd_tmp[idx++] = (uint8_t) (3u + (RAW_DEBUG_SNAPSHOT_VALUES_PER_PART * 2u));
	cmd_tmp[idx++] = sequence;
	cmd_tmp[idx++] = part_index;
	cmd_tmp[idx++] = RAW_DEBUG_SNAPSHOT_PARTS;

	for (uint8_t i = 0u; i < RAW_DEBUG_SNAPSHOT_VALUES_PER_PART; i++) {
		uint16_t raw = raw_values[i];
		cmd_tmp[idx++] = (uint8_t) (raw & 0xFFu);
		cmd_tmp[idx++] = (uint8_t) ((raw >> 8) & 0xFFu);
	}

	cmd_tmp[idx] = serial_checksum_sum(cmd_tmp, idx);

	return serial_cdc_tx_enqueue_high(cmd_tmp, (uint16_t) (idx + 1u));
}

/* Echoes the benchmark payload and attaches device-side cycle timestamps. */
void serial_send_benchmark_reply(uint8_t cmd, const uint8_t *payload, uint8_t payload_len, uint64_t dispatch_cycles)
{
	uint8_t cmd_tmp[1 + 1 + 1 + BENCHMARK_MAX_PAYLOAD + 8 + 8 + 4 + 1];
	uint8_t idx = 0;
	uint64_t tx_cycles = benchmark_cycles64();

	if (payload_len > BENCHMARK_MAX_PAYLOAD) {
		payload_len = BENCHMARK_MAX_PAYLOAD;
	}

	cmd_tmp[idx++] = 0xFF;
	cmd_tmp[idx++] = cmd;
	cmd_tmp[idx++] = payload_len + 20;
	memcpy(&cmd_tmp[idx], payload, payload_len);
	idx += payload_len;
	benchmark_write_u64_le(&cmd_tmp[idx], dispatch_cycles);
	idx += 8;
	benchmark_write_u64_le(&cmd_tmp[idx], tx_cycles);
	idx += 8;
	benchmark_write_u32_le(&cmd_tmp[idx], SystemCoreClock);
	idx += 4;
	cmd_tmp[idx] = serial_checksum_sum(cmd_tmp, idx);
	(void) serial_cdc_tx_enqueue_high(cmd_tmp, idx + 1);
}

/* One CDC IN packet, the most usb_reporter_cdc_enqueue() takes. */
#define FOCUS_FRAME_MAX 64u

uint8_t serial_capsense_debug_emit_focus(const float *focus_values, uint8_t count,
		const uint8_t *vofa_tail, uint8_t tail_len)
{
	uint8_t frame[FOCUS_FRAME_MAX];
	uint16_t len = (uint16_t) (count * sizeof(float));

	if ((focus_values == NULL) || (count == 0u) ||
			((vofa_tail == NULL) && (tail_len != 0u)) ||
			((uint16_t) (len + tail_len) > sizeof(frame))) {
		return 0u;
	}
	/* One JustFloat frame, the floats and VOFA's tail, is one packet: queued
	 * whole or dropped whole. Sent as two, a full low queue (one frame per
	 * Touch_Task pass, one packet per UsbTx pass) kept the floats and dropped
	 * the tail, and a reply to a COM-port command, which the high queue serves
	 * first, could land between them; VOFA+ lost its frame boundary. */
	memcpy(frame, focus_values, len);
	if (tail_len != 0u) {
		memcpy(&frame[len], vofa_tail, tail_len);
	}
	return serial_cdc_tx_enqueue_low(frame, (uint16_t) (len + tail_len));
}

uint8_t serial_capsense_debug_emit_raw(const uint16_t *raw_values, uint8_t value_count)
{
	return mai2_hid_raw_debug_stream(raw_values, value_count);
}
