/* Host-native fixture for the re-closure filter in button.c. The real button.c
 * runs against fake GPIO levels, one button_scan() per 3 ms Button_Task pass;
 * each case drives one key through closed/open phases and checks what the scan
 * reports in button[]. No target hardware is involved. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); return 1; } } while (0)

typedef struct { uint32_t Pin, Mode, Pull; } GPIO_InitTypeDef;
#define GPIO_MODE_INPUT 0u
#define GPIO_PULLDOWN 2u
#define GPIO_PIN_0 (1u << 0)
#define GPIO_PIN_1 (1u << 1)
#define GPIO_PIN_2 (1u << 2)
#define GPIO_PIN_3 (1u << 3)
#define GPIO_PIN_4 (1u << 4)
#define GPIO_PIN_10 (1u << 10)
#define GPIO_PIN_11 (1u << 11)
static uint16_t fake_level[3] = {0xFFFFu, 0xFFFFu, 0xFFFFu};
#define GPIOA (&fake_level[0])
#define GPIOB (&fake_level[1])
#define GPIOC (&fake_level[2])
static uint8_t HAL_GPIO_ReadPin(uint16_t *port, uint32_t pin) { return (*port & pin) ? 1u : 0u; }
static void HAL_GPIO_Init(uint16_t *port, GPIO_InitTypeDef *init) { (void)port; (void)init; }
static void osDelay(uint32_t ms) { (void)ms; }
static void Board_ButtonActivityLed_Set(uint8_t level) { (void)level; }

/* FIRMWARE_MODULE */

#define SCAN_MS 3
/* Both ports pull up here, so a closed key reads low on either. */
static void set_key(uint16_t *port, uint32_t pin, int closed)
{
	if (closed) *port = (uint16_t)(*port & ~pin); else *port = (uint16_t)(*port | pin);
}

static int rises, falls, last_reported;
static int first_rise_scan, scan_no;

/* Hold the key in one state for `ms`, counting the edges the scan reports. */
static void run_key(uint16_t *port, uint32_t pin, int byte, uint8_t bit, int closed, int ms)
{
	set_key(port, pin, closed);
	for (int t = 0; t < ms; t += SCAN_MS) {
		int reported;
		button_scan();
		reported = (button[byte] >> bit) & 1;
		if (reported && !last_reported) { rises++; if (first_rise_scan < 0) first_rise_scan = scan_no; }
		if (!reported && last_reported) falls++;
		last_reported = reported;
		scan_no++;
	}
}
#define K2_RUN(closed, ms) run_key(GPIOA, GPIO_PIN_1, 0, 1, (closed), (ms))
static void reset_edges(void) { rises = falls = 0; first_rise_scan = -1; scan_no = 0; }
/* Let any window end, so the next press starts clean. */
static void settle(void) { K2_RUN(0, 60); reset_edges(); }

int main(int argc, char **argv)
{
	int test = (argc > 1) ? atoi(argv[1]) : -1;
	button_init();
	settle();
	if (test == 0) {
		/* A first press and every release pass on the scan that sees them. */
		K2_RUN(1, 45);
		CHECK(rises == 1); CHECK(first_rise_scan == 0); CHECK(last_reported == 1);
		set_key(GPIOA, GPIO_PIN_1, 0);
		button_scan();
		CHECK((button[0] & GPIO_PIN_1) == 0u);
		last_reported = 0;
		settle();
		K2_RUN(1, 3);
		CHECK(rises == 1);
	} else if (test == 1) {
		/* PRE-FIX FAIL. The measured rebound shapes never reach the host. */
		static const int shapes[][2] = {
			{9, 9}, {9, 12}, {9, 15}, {12, 3}, {12, 6}, {12, 9}, {12, 12}, {12, 15},
			{15, 6}, {15, 12}, {18, 6}, {21, 9}, {6, 15}, {6, 18}, {3, 15}
		};
		for (size_t i = 0; i < sizeof(shapes) / sizeof(shapes[0]); i++) {
			settle();
			K2_RUN(1, 45);
			K2_RUN(0, shapes[i][0]);
			K2_RUN(1, shapes[i][1]);
			K2_RUN(0, 60);
			if (rises != 1 || falls != 1) {
				fprintf(stderr, "gap %d dur %d: rises %d falls %d\n", shapes[i][0], shapes[i][1], rises, falls);
				return 1;
			}
		}
	} else if (test == 2) {
		/* PRE-FIX FAIL. A chain of rebounds: each opening restarts the window. */
		K2_RUN(1, 45);
		for (int i = 0; i < 4; i++) { K2_RUN(0, 12); K2_RUN(1, 12); }
		K2_RUN(0, 18);
		K2_RUN(1, 9);
		K2_RUN(0, 60);
		CHECK(rises == 1); CHECK(falls == 1);
	} else if (test == 3) {
		/* PRE-FIX FAIL. A real re-press inside the window comes out 18 ms late
		 * and is held until it opens, with no extra edge. */
		K2_RUN(1, 45);
		K2_RUN(0, 15);
		CHECK(rises == 1); CHECK(falls == 1);
		reset_edges();
		K2_RUN(1, 15);
		CHECK(rises == 0);
		K2_RUN(1, 3);
		CHECK(rises == 0);
		K2_RUN(1, 3);
		CHECK(rises == 1); CHECK(first_rise_scan == 6);
		K2_RUN(1, 40);
		CHECK(last_reported == 1); CHECK(rises == 1); CHECK(falls == 0);
		set_key(GPIOA, GPIO_PIN_1, 0);
		button_scan();
		CHECK((button[0] & GPIO_PIN_1) == 0u);
	} else if (test == 4) {
		/* PRE-FIX FAIL in the first half. The edges of both limits. */
		K2_RUN(1, 45); K2_RUN(0, 21); K2_RUN(1, 3);
		CHECK(rises == 1);				/* 21 ms after opening: inside */
		K2_RUN(0, 60);
		reset_edges();
		K2_RUN(1, 45); K2_RUN(0, 12); K2_RUN(1, 18); K2_RUN(0, 60);
		CHECK(rises == 1);				/* 18 ms closed: dropped */
		reset_edges();
		K2_RUN(1, 45); K2_RUN(0, 12); K2_RUN(1, 21); K2_RUN(0, 60);
		CHECK(rises == 2);				/* 21 ms closed: reported */
		reset_edges();
		K2_RUN(1, 45); K2_RUN(0, 24);
		reset_edges();
		K2_RUN(1, 3);
		CHECK(rises == 1); CHECK(first_rise_scan == 0);	/* 24 ms: a plain press */
	} else if (test == 5) {
		/* A rebound on one key does not touch another key's first press. */
		K2_RUN(1, 45);
		K2_RUN(0, 9);
		set_key(GPIOA, GPIO_PIN_3, 1);
		button_scan();
		CHECK((button[0] & GPIO_PIN_3) != 0u);
		set_key(GPIOA, GPIO_PIN_3, 0);
	} else if (test == 6) {
		/* PRE-FIX FAIL. A function pin bounces too: a Coin (PB1) rebound must
		 * not become a second credit. Each pin has its own filter. */
		static const struct { uint16_t *port; uint32_t pin; uint8_t bit; } pins[] = {
			{GPIOC, GPIO_PIN_4, 0}, {GPIOB, GPIO_PIN_0, 1}, {GPIOB, GPIO_PIN_1, 2},
			{GPIOB, GPIO_PIN_2, 3}, {GPIOB, GPIO_PIN_10, 4}, {GPIOB, GPIO_PIN_11, 5}
		};
		for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
			reset_edges(); last_reported = 0;
			run_key(pins[i].port, pins[i].pin, 1, pins[i].bit, 1, 45);
			run_key(pins[i].port, pins[i].pin, 1, pins[i].bit, 0, 12);
			run_key(pins[i].port, pins[i].pin, 1, pins[i].bit, 1, 9);
			run_key(pins[i].port, pins[i].pin, 1, pins[i].bit, 0, 60);
			if (rises != 1 || falls != 1) { fprintf(stderr, "function bit %u: rises %d falls %d\n", pins[i].bit, rises, falls); return 1; }
		}
	} else if (test == 7) {
#ifdef HAS_RECLOSURE_STATS
		button_reclosure_stats_t stats;
		button_reclosure_stats_get(&stats);
		CHECK(stats.swallowed_count == 0u); CHECK(stats.delayed_count == 0u);
		K2_RUN(1, 45); K2_RUN(0, 12); K2_RUN(1, 9); K2_RUN(0, 12); K2_RUN(1, 40); K2_RUN(0, 60);
		button_reclosure_stats_get(&stats);
		CHECK(stats.swallowed_count == 1u); CHECK(stats.delayed_count == 1u);
#else
		fprintf(stderr, "no re-closure stats in this revision\n");
		return 1;
#endif
	} else {
		return 2;
	}
	return 0;
}
