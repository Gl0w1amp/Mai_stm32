/* Host-native fixture for the binary LED_BUTTON (0x14) command. The real
 * handler from serial_commands.c and the complete real LED engine (led_state.c)
 * are spliced in below and driven with whole command frames, so what is pinned
 * is what reaches the WS2812 layer: the colour written per button LED, when it
 * is written, where a fade starts, where it ends and how many LED-task passes
 * it takes. WS2812 output, the HAL tick, the input snapshot and the FreeRTOS
 * mutex are fakes; no target hardware is involved. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t tick;
static unsigned frame_len_field;	/* LED_BUTTON Len under test, for the messages */
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d [Len=%u]: %s\n", __LINE__, frame_len_field, #x); return 1; } } while (0)

/* ---- FreeRTOS / HAL / WS2812 fakes ------------------------------------- */
typedef int BaseType_t;
typedef uint32_t TickType_t;
#define pdTRUE 1
#define portMAX_DELAY 0xFFFFFFFFu

typedef struct { int held; } fake_mutex_t;
typedef fake_mutex_t *SemaphoreHandle_t;

static fake_mutex_t led_mutex;
static unsigned mutex_takes;
static unsigned mutex_gives;
static int lock_faults;		/* broken locking contract */

static SemaphoreHandle_t xSemaphoreCreateMutex(void) { return &led_mutex; }

static BaseType_t xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t wait)
{
	(void)wait;
	mutex_takes++;
	if (mutex->held++ != 0) {
		lock_faults++;
	}
	return pdTRUE;
}

static BaseType_t xSemaphoreGive(SemaphoreHandle_t mutex)
{
	mutex_gives++;
	if (--mutex->held != 0) {
		lock_faults++;
	}
	return pdTRUE;
}

/* The engine reads the tick where it arms the host deadline, which the LED
 * task reads too: only ever with the LED state lock held. */
static uint32_t HAL_GetTick(void)
{
	if (led_mutex.held != 1) {
		lock_faults++;
	}
	return tick;
}

/* Everything that reaches the WS2812 layer since out_reset(). */
#define BUTTONS 8u
static struct {
	unsigned writes;		/* LED_set() calls, any LED */
	unsigned refreshes;		/* LED_refresh() calls */
	unsigned count[BUTTONS];	/* LED_set() calls per button LED */
	uint8_t first[BUTTONS][3];	/* first colour written */
	uint8_t last[BUTTONS][3];	/* latest colour written */
	unsigned long last_pass[BUTTONS];	/* LED-task pass of the latest write */
} out;
static unsigned long led_task_pass;

static void out_reset(void)
{
	memset(&out, 0, sizeof(out));
	led_task_pass = 0u;
}

static void LED_set(uint8_t led_no, uint8_t r, uint8_t g, uint8_t b)
{
	/* Pixels change only under the lock: the LED task builds the DMA buffer
	 * from them under the same lock. */
	if (led_mutex.held != 1) {
		lock_faults++;
	}
	out.writes++;
	if (led_no >= BUTTONS) {
		return;		/* counted in writes only: fails every per-LED total */
	}
	if (out.count[led_no]++ == 0u) {
		out.first[led_no][0] = r; out.first[led_no][1] = g; out.first[led_no][2] = b;
	}
	out.last[led_no][0] = r; out.last[led_no][1] = g; out.last[led_no][2] = b;
	out.last_pass[led_no] = led_task_pass;
}

static void LED_refresh(void) { out.refreshes++; }

/* FIRMWARE_MODULE */

uint8_t input_snapshot_get_latest(input_snapshot_t *snapshot_out)
{
	(void)snapshot_out;
	return 0u;	/* no buttons held: the local default mode renders idle */
}

/* ---- test world ---------------------------------------------------------- */
/* docs/communication-commands.md: a fade takes 4095 / Speed * 8 LED-task passes. */
#define FADE_PASSES(speed) ((unsigned long)(4095u / (speed) * 8u))
#define LONGEST_FADE FADE_PASSES(1u)

/* Colour each button LED shows before the frame under test arrives. */
static const uint8_t shown_before[BUTTONS][3] = {
	{100u, 101u, 102u}, {110u, 111u, 112u}, {120u, 121u, 122u}, {130u, 131u, 132u},
	{140u, 141u, 142u}, {150u, 151u, 152u}, {160u, 161u, 162u}, {170u, 171u, 172u}};

/* Firmware after boot: local default mode, host timeout as configured. */
static void world(uint16_t host_timeout_ms)
{
	tick = 1000u;
	(void)LED_StateLockInit();
	(void)LED_StateLock();
	(void)LED_ConfigSet(0u, 32u, host_timeout_ms);
	LED_StateMachineInit(tick);
	(void)LED_SetMode(LED_MODE_AUTO, tick);
	for (uint8_t i = 0u; i < BUTTONS; i++) {
		set_led_immediate(i, shown_before[i][0], shown_before[i][1], shown_before[i][2]);
	}
	LED_StateUnlock();
	mutex_takes = 0u;
	mutex_gives = 0u;
	out_reset();
}

static LED_Status status(void)
{
	LED_Status s;

	memset(&s, 0xFF, sizeof(s));
	(void)LED_StateLock();
	LED_StatusSnapshot(&s, tick);
	LED_StateUnlock();
	return s;
}

static int host_controlled(void)
{
	LED_Status s = status();

	return (s.host_active == 1u) && (s.mode == LED_MODE_HOST_CONTROLLED);
}

static int local_mode(void)
{
	LED_Status s = status();

	return (s.host_active == 0u) && (s.mode == LED_MODE_IDLE);
}

/* One LED_Task pass without the state machine: fades only. */
static void fade_pass(void)
{
	led_task_pass++;
	(void)LED_StateLock();
	LED_ServiceFade();
	LED_StateUnlock();
}

/* One LED_Task pass at the current tick. */
static void service(void)
{
	(void)LED_StateLock();
	LED_ServiceStateMachine(tick);
	LED_StateUnlock();
}

/* A whole command frame the way the Command task hands it to the handler.
 * The complete payload area is filled whatever Len says, so a handler that
 * reads a layout the length does not announce renders `payload`, not zeros. */
#define MAX_PAYLOAD (SERIAL_FRAME_MAX_LEN - 4u)
static unsigned handler_takes, handler_gives;	/* LED state lock use of the handler alone */

static void send_frame(unsigned len_field, const uint8_t payload[MAX_PAYLOAD])
{
	uint8_t rx[SERIAL_FRAME_MAX_LEN];
	serial_command_context_t ctx;

	memset(&ctx, 0, sizeof(ctx));
	memset(rx, 0, sizeof(rx));
	rx[0] = 0xFFu;
	rx[1] = SERIAL_CMD_LED_BUTTON;
	rx[2] = (uint8_t)len_field;
	memcpy(&rx[3], payload, MAX_PAYLOAD);
	if (len_field <= MAX_PAYLOAD) {
		uint8_t sum = 0u;

		for (unsigned i = 0u; i < 3u + len_field; i++) {
			sum = (uint8_t)(sum + rx[i]);
		}
		rx[3u + len_field] = sum;
		ctx.len = (uint8_t)(len_field + 4u);
	} else {
		ctx.len = SERIAL_FRAME_MAX_LEN;	/* cannot pass the parser; handler alone */
	}
	ctx.data = rx;
	frame_len_field = len_field;
	mutex_takes = 0u;
	mutex_gives = 0u;
	handle_serial_cmd_led_button(&ctx);
	handler_takes = mutex_takes;
	handler_gives = mutex_gives;
}

/* What one accepted frame has to do to one button LED. */
typedef struct {
	uint8_t written_by_frame;	/* LED_set() calls made by the handler itself */
	uint8_t frame_colour[3];	/* ...and the colour, if any */
	uint8_t speed;			/* 0: no fade follows */
	uint8_t fade_from[3];
	uint8_t fade_to[3];
} expect_t;

static int same(const uint8_t a[3], const uint8_t b[3]) { return memcmp(a, b, 3u) == 0; }

static int rendered(const expect_t e[BUTTONS], unsigned refreshes)
{
	unsigned writes = 0u;
	unsigned long longest = 0u;

	/* The handler: one lock round trip, host control taken. */
	CHECK(handler_takes == 1u);
	CHECK(handler_gives == 1u);
	CHECK(led_mutex.held == 0);
	CHECK(host_controlled());
	for (unsigned i = 0u; i < BUTTONS; i++) {
		if (out.count[i] != e[i].written_by_frame) {
			fprintf(stderr, "Len=%u LED %u: %u writes by the frame, expected %u\n",
					frame_len_field, i, out.count[i], e[i].written_by_frame);
			return 1;
		}
		if ((e[i].written_by_frame != 0u) && !same(out.last[i], e[i].frame_colour)) {
			fprintf(stderr, "Len=%u LED %u: frame wrote %u,%u,%u expected %u,%u,%u\n",
					frame_len_field, i, out.last[i][0], out.last[i][1], out.last[i][2],
					e[i].frame_colour[0], e[i].frame_colour[1], e[i].frame_colour[2]);
			return 1;
		}
		writes += e[i].written_by_frame;
	}
	CHECK(out.writes == writes);
	CHECK(out.refreshes == refreshes);

	/* The fades the frame started, run to the end by the LED task. The colour
	 * steps are smaller than one count on the first pass (every test colour
	 * moves by less than the shortest fade has passes), so the first fade
	 * write is the start colour itself. */
	out_reset();
	for (unsigned long pass = 0u; pass < LONGEST_FADE + 8u; pass++) {
		fade_pass();
	}
	for (unsigned i = 0u; i < BUTTONS; i++) {
		if (e[i].speed == 0u) {
			CHECK(out.count[i] == 0u);
			continue;
		}
		if ((out.count[i] != FADE_PASSES(e[i].speed)) ||
				(out.last_pass[i] != FADE_PASSES(e[i].speed)) ||
				!same(out.first[i], e[i].fade_from) || !same(out.last[i], e[i].fade_to)) {
			fprintf(stderr, "Len=%u LED %u: fade %u,%u,%u -> %u,%u,%u in %lu passes (%u writes), "
					"expected %u,%u,%u -> %u,%u,%u in %lu\n", frame_len_field, i,
					out.first[i][0], out.first[i][1], out.first[i][2],
					out.last[i][0], out.last[i][1], out.last[i][2],
					out.last_pass[i], out.count[i],
					e[i].fade_from[0], e[i].fade_from[1], e[i].fade_from[2],
					e[i].fade_to[0], e[i].fade_to[1], e[i].fade_to[2],
					FADE_PASSES(e[i].speed));
			return 1;
		}
		if (FADE_PASSES(e[i].speed) > longest) {
			longest = FADE_PASSES(e[i].speed);
		}
	}
	CHECK(out.refreshes == longest);	/* one refresh per pass that moved a colour */
	CHECK(host_controlled());
	CHECK(lock_faults == 0);
	return 0;
}

/* Payload bytes 0..59. Byte 24 is the Speed of the 25-byte layout, which is
 * where the old catch-all took the Speed of every unknown length from. */
static void pattern(uint8_t payload[MAX_PAYLOAD], uint8_t byte24)
{
	for (unsigned i = 0u; i < MAX_PAYLOAD; i++) {
		payload[i] = (uint8_t)(0x21u + i);
	}
	payload[24] = byte24;
}

/* ---- accepted layouts: rendered exactly as before ------------------------ */
/* 24: 8 x [R G B], shown at once. */
static int case_len_24_rgb(void)
{
	uint8_t payload[MAX_PAYLOAD];
	expect_t e[BUTTONS];

	world(0u);
	pattern(payload, 200u);	/* byte 24 is the checksum position here, not a Speed */
	memset(e, 0, sizeof(e));
	for (unsigned i = 0u; i < BUTTONS; i++) {
		e[i].written_by_frame = 1u;
		memcpy(e[i].frame_colour, &payload[i * 3u], 3u);
	}
	send_frame(24u, payload);
	return rendered(e, 1u);
}

/* 25: 8 x [R G B] + one Speed. Non-zero: all eight fade from the colour they
 * show to the new one and the frame itself writes nothing. Zero: same as 24. */
static int case_len_25_rgb_speed(void)
{
	uint8_t payload[MAX_PAYLOAD];
	expect_t e[BUTTONS];

	world(0u);
	pattern(payload, 100u);
	memset(e, 0, sizeof(e));
	for (unsigned i = 0u; i < BUTTONS; i++) {
		e[i].speed = 100u;
		memcpy(e[i].fade_from, shown_before[i], 3u);
		memcpy(e[i].fade_to, &payload[i * 3u], 3u);
	}
	send_frame(25u, payload);
	if (rendered(e, 0u) != 0) {
		return 1;
	}

	world(0u);
	pattern(payload, 0u);
	memset(e, 0, sizeof(e));
	for (unsigned i = 0u; i < BUTTONS; i++) {
		e[i].written_by_frame = 1u;
		memcpy(e[i].frame_colour, &payload[i * 3u], 3u);
	}
	send_frame(25u, payload);
	return rendered(e, 1u);
}

/* 32: 8 x [R G B Speed]. Speed 0 is shown at once (one refresh for the frame),
 * any other Speed fades that LED from the colour it shows. */
static int case_len_32_rgbs(void)
{
	static const uint8_t speeds[BUTTONS] = {0u, 255u, 200u, 0u, 128u, 100u, 64u, 50u};
	uint8_t payload[MAX_PAYLOAD];
	expect_t e[BUTTONS];

	for (unsigned all_fading = 0u; all_fading < 2u; all_fading++) {
		world(0u);
		pattern(payload, 0x39u);
		memset(e, 0, sizeof(e));
		for (unsigned i = 0u; i < BUTTONS; i++) {
			uint8_t speed = speeds[i];

			if ((all_fading != 0u) && (speed == 0u)) {
				speed = 80u;
			}
			payload[i * 4u] = (uint8_t)(90u + i);
			payload[i * 4u + 1u] = (uint8_t)(60u + i * 5u);
			payload[i * 4u + 2u] = (uint8_t)(200u - i * 7u);
			payload[i * 4u + 3u] = speed;
			e[i].speed = speed;
			if (speed == 0u) {
				e[i].written_by_frame = 1u;
				memcpy(e[i].frame_colour, &payload[i * 4u], 3u);
			} else {
				memcpy(e[i].fade_from, shown_before[i], 3u);
				memcpy(e[i].fade_to, &payload[i * 4u], 3u);
			}
		}
		send_frame(32u, payload);
		/* No Speed 0 in the frame: nothing to show before the first fade pass. */
		if (rendered(e, (all_fading != 0u) ? 0u : 1u) != 0) {
			return 1;
		}
	}
	return 0;
}

/* 56: 8 x [startR G B targetR G B Speed], what Affine_IO sends over vendor HID.
 * The frame shows the start colour (the target for Speed 0) and refreshes once;
 * the fade runs from the start colour of the frame, not from the shown one. */
static int case_len_56_fade(void)
{
	static const uint8_t speeds[BUTTONS] = {255u, 0u, 200u, 128u, 0u, 100u, 64u, 50u};
	uint8_t payload[MAX_PAYLOAD];
	expect_t e[BUTTONS];

	world(0u);
	pattern(payload, 0x39u);
	memset(e, 0, sizeof(e));
	for (unsigned i = 0u; i < BUTTONS; i++) {
		uint8_t *led = &payload[i * 7u];

		led[0] = (uint8_t)(10u + i); led[1] = (uint8_t)(20u + i); led[2] = (uint8_t)(30u + i);
		led[3] = (uint8_t)(70u + i * 3u); led[4] = (uint8_t)(15u + i); led[5] = (uint8_t)(140u - i * 9u);
		led[6] = speeds[i];
		e[i].written_by_frame = 1u;
		e[i].speed = speeds[i];
		memcpy(e[i].frame_colour, (speeds[i] == 0u) ? &led[3] : &led[0], 3u);
		memcpy(e[i].fade_from, &led[0], 3u);
		memcpy(e[i].fade_to, &led[3], 3u);
	}
	send_frame(56u, payload);
	return rendered(e, 1u);
}

/* ---- every other length: ignored ----------------------------------------- */
/* Nothing reaches the LEDs now or later, the local mode stays, the LED state
 * lock is not even taken. Tried from the local mode with both kinds of garbage
 * the old catch-all made of it: shown at once (byte 24 = 0) and faded in. */
static int ignored(unsigned len_field)
{
	static const uint8_t byte24[] = {0u, 0x39u, 255u};
	uint8_t payload[MAX_PAYLOAD];

	for (unsigned v = 0u; v < sizeof(byte24); v++) {
		world(0u);
		pattern(payload, byte24[v]);
		send_frame(len_field, payload);
		if (out.writes != 0u) {
			fprintf(stderr, "Len=%u was rendered: %u LED writes, LED 0 = %u,%u,%u "
					"(payload bytes 0..2 = %u,%u,%u)\n", len_field, out.writes,
					out.last[0][0], out.last[0][1], out.last[0][2],
					payload[0], payload[1], payload[2]);
			return 1;
		}
		CHECK(out.refreshes == 0u);
		CHECK(local_mode());
		CHECK(handler_takes == 0u);
		CHECK(handler_gives == 0u);
		CHECK(led_mutex.held == 0);
		for (unsigned pass = 0u; pass < 300u; pass++) {
			fade_pass();
		}
		CHECK(out.writes == 0u);
		CHECK(out.refreshes == 0u);
		CHECK(local_mode());
		CHECK(lock_faults == 0);
	}
	return 0;
}

static int accepted(unsigned len_field)
{
	return (len_field == 24u) || (len_field == 25u) || (len_field == 32u) || (len_field == 56u);
}

static int case_every_other_length_is_ignored(void)
{
	for (unsigned len_field = 0u; len_field <= 255u; len_field++) {
		if (!accepted(len_field) && (ignored(len_field) != 0)) {
			return 1;
		}
	}
	return 0;
}

/* Under host control an ignored frame is not a host LED command either: it
 * must not restart the host timeout (LED_NotifyHostControl() re-arms it), and
 * the colours of the last valid frame stay. */
static int case_ignored_frame_does_not_rearm_the_host_timeout(void)
{
	static const unsigned lengths[] = {26u, 31u, 33u, 55u, 57u, MAX_PAYLOAD};
	const uint16_t timeout = 300u;
	uint8_t payload[MAX_PAYLOAD];

	for (unsigned n = 0u; n < sizeof(lengths) / sizeof(lengths[0]); n++) {
		uint32_t t0;
		unsigned writes_by_frame;

		world(timeout);
		t0 = tick;
		pattern(payload, 0u);
		send_frame(24u, payload);		/* host control until t0 + 300 */
		CHECK(host_controlled());
		out_reset();

		tick = t0 + 200u;
		pattern(payload, 0u);
		send_frame(lengths[n], payload);
		writes_by_frame = out.writes + out.refreshes;
		while (tick != t0 + timeout) {
			service();
			CHECK(host_controlled());
			tick++;
		}
		service();
		CHECK(local_mode());	/* still host controlled: the frame re-armed it */
		CHECK(writes_by_frame == 0u);
		CHECK(handler_takes == 0u);

		/* A valid frame in the same place does re-arm it. */
		world(timeout);
		pattern(payload, 0u);
		send_frame(24u, payload);
		tick = t0 + 200u;
		send_frame(24u, payload);
		tick = t0 + timeout;
		service();
		CHECK(host_controlled());
		tick = t0 + 200u + timeout;
		service();
		CHECK(local_mode());
		CHECK(lock_faults == 0);
	}
	return 0;
}

/* Before LED_StateLockInit() the lock cannot be taken: an accepted frame then
 * renders nothing and does not release a lock it does not hold. Must run in a
 * fresh process (the mutex is created once). */
static int case_accepted_frame_without_the_lock_renders_nothing(void)
{
	static const unsigned lengths[] = {24u, 25u, 32u, 56u};
	uint8_t payload[MAX_PAYLOAD];

	tick = 1000u;
	out_reset();
	pattern(payload, 0u);
	for (unsigned n = 0u; n < sizeof(lengths) / sizeof(lengths[0]); n++) {
		send_frame(lengths[n], payload);
		CHECK(handler_takes == 0u);
		CHECK(handler_gives == 0u);
		CHECK(out.writes == 0u);
		CHECK(out.refreshes == 0u);
	}
	CHECK(lock_faults == 0);
	return 0;
}

int main(int argc, char **argv)
{
	int test = (argc > 1) ? atoi(argv[1]) : -1;

	if (SERIAL_CMD_LED_BUTTON != 0x14) {
		fprintf(stderr, "LED_BUTTON is no longer opcode 0x14\n");
		return 1;
	}
	/* 1000 + Len: that one payload length must be ignored. */
	if ((test >= 1000) && (test <= 1255)) {
		if (accepted((unsigned)(test - 1000))) {
			fprintf(stderr, "Len=%d is an accepted layout\n", test - 1000);
			return 2;
		}
		return ignored((unsigned)(test - 1000));
	}
	switch (test) {
	case 0: return case_len_24_rgb();
	case 1: return case_len_25_rgb_speed();
	case 2: return case_len_32_rgbs();
	case 3: return case_len_56_fade();
	case 4: return case_every_other_length_is_ignored();
	case 5: return case_ignored_frame_does_not_rearm_the_host_timeout();
	case 6: return case_accepted_frame_without_the_lock_renders_nothing();
	default:
		fprintf(stderr, "unknown case %d\n", test);
		return 2;
	}
}
