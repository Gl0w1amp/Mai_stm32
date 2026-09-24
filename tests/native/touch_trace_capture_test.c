/* Host-native fixture for the capture side of the touch trace: the UART4
 * accept stamp, the latch under the take lock and the simulator's stamp.
 * Spliced in below: the receive half of capsense_uart.c (stream, accept,
 * protocol detection, capsense_take_latest_snapshot) and all of
 * capsense_sim.c, built with CAPSENSE_SIMULATED_TOUCH_ENABLE as the case
 * needs. The "ISR" delivers frames through capsense_uart_stream_feed(), also
 * from inside the take lock's critical_section_enter(), which is the last
 * instant before the task masks interrupts. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); return 1; } } while (0)

typedef int DMA_HandleTypeDef;
static uint32_t tick = 5000u;
static uint32_t fake_us = 777000u;
static int lock_depth;
static uint8_t *isr_frame;
static void feed(uint8_t *frame);

static uint32_t HAL_GetTick(void) { return tick; }

static uint32_t critical_section_enter(void)
{
	if (isr_frame != NULL) {
		uint8_t *frame = isr_frame;
		isr_frame = NULL;
		feed(frame);
	}
	lock_depth++;
	return 0u;
}

static void critical_section_exit(uint32_t primask)
{
	(void)primask;
	lock_depth--;
}

/* FIRMWARE_MODULE */

packet_capsense_t Touch;
packet_capsense_t capsense_rx_touch;
FlashData Flash;
volatile uint8_t capsense_data_ready;
volatile uint8_t capsense_protocol_version;
uint8_t capsense_checksum_last;
uint8_t capsense_legacy_payload_offset;
volatile uint8_t capsense_protocol1_confirm_count;
volatile uint8_t capsense_protocol2_confirm_count;
volatile uint8_t capsense_ambiguous_streak;
uint8_t capsense_ambiguous_last_sum;
uint8_t capsense_ambiguous_prev_sum;
uint8_t capsense_ambiguous_prev_byte69;
uint8_t capsense_ambiguous_forms;
volatile uint32_t capsense_frame_counter;
capsense_uart_stats_t capsense_uart_stats;
volatile uint32_t capsense_last_good_frame_tick;
volatile uint32_t capsense_last_real_frame_tick;
volatile uint32_t capsense_last_error_tick;

uint32_t touch_trace_now_us(void) { return fake_us; }
void capsense_uart_stats_note_parse_fail(void) {}
void capsense_uart_stats_note_empty_packet(void) {}

static void feed(uint8_t *frame)
{
	uint16_t accepted = 0u, rejected = 0u;

	capsense_uart_stream_feed(frame, 70u, &accepted, &rejected);
}

/* A checksum-protocol frame; `low` is channel 0's low byte (non-zero, so the
 * frame is not also a plausible legacy frame). */
static void checksum_frame(uint8_t *p, uint8_t low)
{
	uint8_t sum = 0u;

	memset(p, 0, 70u);
	for (int i = 0; i < 34; i++) {
		p[2 + 2 * i] = 0xB0u;
	}
	p[1] = low;
	for (int i = 0; i < 69; i++) {
		sum = (uint8_t)(sum + p[i]);
	}
	p[69] = sum;
}

/* A real frame's receive time, and what the task latches with it. */
static int case_isr_stamp_and_latch(void)
{
	uint8_t a[70], b[70];

	checksum_frame(a, 0x11u);
	fake_us = 1000u;
	feed(a);
	fake_us = 2000u;
	feed(a);			/* locks the protocol */
	CHECK((capsense_protocol_version == 1u) && (capsense_frame_counter == 2u));
	CHECK(capsense_last_frame_us == 2000u);
	CHECK(capsense_take_latest_snapshot() == 1u);
	CHECK(lock_depth == 0);
	CHECK((capsense_published_frame_us == 2000u) && (capsense_published_isr_count == 2u));
	CHECK(capsense_published_frame_sim == 0u);
	CHECK(Touch.channel_raw[0] == 0xB011u);

	/* The ISR accepts the next frame right before the task masks: the task
	 * takes that one, with its own stamp and count. */
	checksum_frame(b, 0x22u);
	fake_us = 3000u;
	isr_frame = b;
	CHECK(capsense_take_latest_snapshot() == 1u);
	CHECK(Touch.channel_raw[0] == 0xB022u);
	CHECK((capsense_published_frame_us == 3000u) && (capsense_published_isr_count == 3u));

	/* A frame accepted after the take (between the take and the trace hook)
	 * moves the ISR-side stamp only; the published frame keeps its own. */
	fake_us = 4000u;
	feed(a);
	CHECK((capsense_last_frame_us == 4000u) && (capsense_frame_counter == 4u));
	CHECK((capsense_published_frame_us == 3000u) && (capsense_published_isr_count == 3u));
	CHECK(Touch.channel_raw[0] == 0xB022u);
	CHECK(capsense_take_latest_snapshot() == 1u);
	CHECK((capsense_published_frame_us == 4000u) && (capsense_published_isr_count == 4u));
	return 0;
}

/* Simulated frames: stamped like real ones, and flagged. */
static int case_sim_stamp(void)
{
#if CAPSENSE_SIMULATED_TOUCH_ENABLE
	capsense_sim_context_t ctx;

	capsense_sim_reset(tick);
	tick += 2000u;			/* past the simulator's start delay */
	fake_us = 123456u;
	CHECK(capsense_take_latest_snapshot() == 1u);
	CHECK(capsense_frame_counter == 1u);
	CHECK(capsense_last_frame_us == 123456u);
	CHECK((capsense_published_frame_us == 123456u) && (capsense_published_isr_count == 1u));
	CHECK(capsense_published_frame_sim == 1u);

	/* A NULL stamp pointer is tolerated. */
	memset(&ctx, 0, sizeof(ctx));
	ctx.rx_touch = &capsense_rx_touch;
	ctx.data_ready = &capsense_data_ready;
	ctx.last_good_frame_tick = &capsense_last_good_frame_tick;
	ctx.frame_counter = &capsense_frame_counter;
	ctx.protocol_version = &capsense_protocol_version;
	ctx.uart_stats = &capsense_uart_stats;
	ctx.logical_to_channel = Flash.touch_sheet;
	ctx.last_frame_us = NULL;
	ctx.now_us = 999u;
	tick += 10u;
	capsense_sim_maybe_generate(&ctx, tick);
	CHECK((capsense_data_ready == 1u) && (capsense_frame_counter == 2u));
	CHECK(capsense_last_frame_us == 123456u);

	/* A real frame after the simulator: no SIM flag. */
	{
		uint8_t a[70];
		capsense_data_ready = 0u;
		checksum_frame(a, 0x33u);
		fake_us = 200000u;
		feed(a);
		CHECK(capsense_take_latest_snapshot() == 1u);
		CHECK((capsense_published_frame_us == 200000u) && (capsense_published_frame_sim == 0u));
	}
	return 0;
#else
	fprintf(stderr, "built without the simulator\n");
	return 1;
#endif
}

int main(int argc, char **argv)
{
	int test = (argc > 1) ? atoi(argv[1]) : -1;

	for (uint8_t i = 0u; i < 34u; i++) {
		Flash.touch_sheet[i] = i;
	}
	switch (test) {
	case 0: return case_isr_stamp_and_latch();
	case 1: return case_sim_stamp();
	default:
		fprintf(stderr, "unknown case %d\n", test);
		return 2;
	}
}
