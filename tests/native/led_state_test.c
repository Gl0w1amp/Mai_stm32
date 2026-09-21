/* Host-native fixture for the host-control timeout of led_state.c. The complete
 * real module is spliced in below and driven through its public API the way
 * the firmware drives it (LED state lock held around every call), against a
 * controllable HAL tick. WS2812 output, the input snapshot and the FreeRTOS
 * mutex are fakes; no target hardware is involved. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t tick;
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d [tick=0x%08lX]: %s\n", __LINE__, (unsigned long)tick, #x); return 1; } } while (0)

/* ---- FreeRTOS / HAL / WS2812 fakes ------------------------------------- */
typedef int BaseType_t;
typedef uint32_t TickType_t;
#define pdTRUE 1
#define portMAX_DELAY 0xFFFFFFFFu

typedef struct { int held; } fake_mutex_t;
typedef fake_mutex_t *SemaphoreHandle_t;

static fake_mutex_t led_mutex;
static int lock_faults;		/* broken locking contract, see HAL_GetTick() */

static SemaphoreHandle_t xSemaphoreCreateMutex(void) { return &led_mutex; }

static BaseType_t xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t wait)
{
	(void)wait;
	if (mutex->held++ != 0) {
		lock_faults++;
	}
	return pdTRUE;
}

static BaseType_t xSemaphoreGive(SemaphoreHandle_t mutex)
{
	if (--mutex->held != 0) {
		lock_faults++;
	}
	return pdTRUE;
}

/* The module reads the tick only where it arms the host deadline, and that
 * deadline is shared between the Command task and the LED task: every such
 * read has to happen with the LED state lock held. */
static uint32_t HAL_GetTick(void)
{
	if (led_mutex.held != 1) {
		lock_faults++;
	}
	return tick;
}

static void LED_set(uint8_t led_no, uint8_t r, uint8_t g, uint8_t b)
{
	(void)led_no; (void)r; (void)g; (void)b;
}

static void LED_refresh(void) { }

/* FIRMWARE_MODULE */

uint8_t input_snapshot_get_latest(input_snapshot_t *snapshot_out)
{
	(void)snapshot_out;
	return 0u;	/* no buttons held: the local default mode renders idle */
}

/* ---- test world: the firmware's callers, lock included ------------------ */
static void world(uint32_t t0)
{
	tick = t0;
	(void)LED_StateLockInit();
	(void)LED_StateLock();
	/* Several worlds may run in one process: back to the firmware default of
	 * "no host timeout" before the LED_Task start-up. */
	(void)LED_ConfigSet(0u, 32u, 0u);
	LED_StateMachineInit(tick);
	LED_StateUnlock();
}

/* handle_serial_cmd_led_button(): a normal host LED frame. */
static void host_frame(void)
{
	static const uint8_t rgb[24] = {10u, 20u, 30u};

	(void)LED_StateLock();
	LED_SetButtonFrame(rgb);
	LED_update_button(0u);
	LED_StateUnlock();
}

/* handle_serial_cmd_led_config() */
static uint8_t config(uint8_t idle_effect, uint16_t host_timeout_ms)
{
	uint8_t ok;

	(void)LED_StateLock();
	ok = LED_ConfigSet(idle_effect, 32u, host_timeout_ms);
	LED_StateUnlock();
	return ok;
}

/* One LED_Task pass. */
static void service(void)
{
	(void)LED_StateLock();
	LED_ServiceStateMachine(tick);
	LED_StateUnlock();
}

/* serial_send_led_status_response() */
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

/* Host control was dropped for the local default mode (idle, nothing pressed). */
static int local_mode(void)
{
	LED_Status s = status();

	return (s.host_active == 0u) && (s.mode == LED_MODE_IDLE);
}

/* Serviced every millisecond like the LED task: host control holds up to
 * deadline - 1 and is dropped at the deadline exactly. Compares with != so it
 * also walks across the 32-bit tick wrap. */
static int host_control_ends_at(uint32_t deadline)
{
	while (tick != deadline) {
		service();
		CHECK(host_controlled());
		tick++;
	}
	service();
	CHECK(local_mode());
	return 0;
}

/* Every millisecond for a while, then probes over the whole tick range: both
 * halves of the signed deadline compare, and the wrap. Leaves tick untouched. */
static int host_control_never_ends(void)
{
	static const uint32_t later[] = {10000u, 0x7FFFFFFFu, 0x80000000u, 0x80000001u,
			0xC0000000u, 0xFFFFFFFFu};
	const uint32_t t = tick;

	for (uint32_t ms = 0u; ms <= 1000u; ms++) {
		tick = t + ms;
		service();
		CHECK(host_controlled());
	}
	for (size_t i = 0u; i < sizeof(later) / sizeof(later[0]); i++) {
		tick = t + later[i];
		service();
		CHECK(host_controlled());
	}
	tick = t;
	return 0;
}

/* The defect: LED_ConfigSet() stored the new timeout without re-arming the host
 * deadline. Enabling the timeout (0 -> N) under host control left the deadline
 * at 0, and "now reached 0" is true below 2^31 ms of uptime - host control was
 * dropped at once - and false from 2^31 ms on - no timeout at all - until the
 * next host LED frame armed it. */
static int case_timeout_enabled_under_host_control(uint32_t t0)
{
	const uint16_t n = 500u;

	world(t0);
	host_frame();		/* timeout 0: no deadline is armed */
	CHECK(status().host_timeout_ms == 0u);
	tick += 5u;
	service();
	CHECK(host_controlled());

	tick += 5u;
	CHECK(config(0u, n) == 1u);
	service();
	CHECK(host_controlled());	/* not dropped by the change itself... */
	CHECK(host_control_ends_at(t0 + 10u + n) == 0);	/* ...but N ms after it */
	CHECK(lock_faults == 0);
	return 0;
}

static int case_timeout_disabled_under_host_control(void)
{
	const uint32_t t0 = 1000u;
	LED_Status s;

	world(t0);
	CHECK(config(0u, 300u) == 1u);	/* not host-controlled yet: nothing to arm */
	CHECK(status().host_active == 0u);
	host_frame();			/* deadline t0 + 300 */
	tick = t0 + 100u;
	CHECK(config(0u, 0u) == 1u);
	s = status();
	CHECK((s.host_timeout_ms == 0u) && (s.host_remaining_ms == 0u));
	CHECK(host_control_never_ends() == 0);	/* sweeps past the old t0 + 300 */

	/* Enabled again: timed from this change, not from the deadline that was
	 * armed before the timeout was switched off. */
	tick = t0 + 5000u;
	CHECK(config(0u, 300u) == 1u);
	service();
	CHECK(host_controlled());
	CHECK(host_control_ends_at(t0 + 5300u) == 0);
	CHECK(lock_faults == 0);
	return 0;
}

/* Between two non-zero timeouts the old deadline must not survive either. */
static int case_timeout_changed_under_host_control(void)
{
	const uint32_t t0 = 1000u;
	uint32_t t;

	world(t0);
	CHECK(config(0u, 300u) == 1u);
	host_frame();			/* deadline t0 + 300 */
	tick = t0 + 100u;
	CHECK(config(0u, 1000u) == 1u);	/* longer: t0 + 1100 */
	CHECK(host_control_ends_at(t0 + 1100u) == 0);

	host_frame();			/* back under host control, deadline t + 1000 */
	t = tick;
	tick = t + 100u;
	CHECK(config(0u, 200u) == 1u);	/* shorter: t + 300 */
	CHECK(host_control_ends_at(t + 300u) == 0);

	/* Every accepted config write restarts the timeout, also with an unchanged
	 * value: it is a host LED command like any other. */
	host_frame();
	t = tick;
	tick = t + 150u;
	CHECK(config(1u, 200u) == 1u);
	CHECK(host_control_ends_at(t + 350u) == 0);
	CHECK(lock_faults == 0);
	return 0;
}

/* Unchanged behaviour: a host LED frame arms and re-arms the deadline. */
static int case_host_frame_still_rearms(void)
{
	const uint32_t t0 = 1000u;
	uint32_t t;

	world(t0);
	CHECK(config(0u, 300u) == 1u);
	host_frame();			/* t0 + 300 */
	tick = t0 + 200u;
	host_frame();			/* t0 + 500 */
	CHECK(host_control_ends_at(t0 + 500u) == 0);

	/* A frame after a config change is timed with the new timeout. */
	host_frame();
	t = tick;
	tick = t + 50u;
	CHECK(config(0u, 400u) == 1u);	/* t + 450 */
	tick = t + 150u;
	host_frame();			/* t + 550 */
	CHECK(host_control_ends_at(t + 550u) == 0);

	/* A frame takes host control back after a timeout. */
	host_frame();
	CHECK(host_controlled());
	CHECK(host_control_ends_at(t + 550u + 400u) == 0);
	CHECK(lock_faults == 0);
	return 0;
}

static int case_rejected_or_local_config_arms_nothing(void)
{
	const uint32_t t0 = 1000u;
	uint32_t t;

	world(t0);
	CHECK(config(0u, 300u) == 1u);
	host_frame();			/* t0 + 300 */
	tick = t0 + 100u;
	CHECK(config(0u, 10001u) == 0u);	/* timeout above the maximum */
	CHECK(config(2u, 9000u) == 0u);		/* unknown idle effect */
	CHECK(status().host_timeout_ms == 300u);
	CHECK(host_control_ends_at(t0 + 300u) == 0);	/* neither one re-armed it */

	/* Not host-controlled: the change neither takes host control nor arms a
	 * deadline; the next host frame starts the timeout. */
	tick += 50u;
	CHECK(config(0u, 700u) == 1u);
	for (uint32_t ms = 0u; ms < 1500u; ms++) {
		service();
		CHECK(local_mode());
		tick++;
	}
	host_frame();
	t = tick;
	CHECK(host_control_ends_at(t + 700u) == 0);
	CHECK(lock_faults == 0);
	return 0;
}

/* The LED_CONFIG reply is built right after the change: it must already show
 * the re-armed remaining time (it read 0 below 2^31 ms and 65535 above). */
static int case_status_reports_the_rearmed_deadline(void)
{
	static const uint32_t uptimes[] = {1000u, 0x80001000u, 0xFFFFFF00u};
	LED_Status s;

	for (size_t i = 0u; i < sizeof(uptimes) / sizeof(uptimes[0]); i++) {
		world(uptimes[i]);
		host_frame();
		tick += 10u;
		CHECK(config(0u, 500u) == 1u);
		s = status();
		CHECK((s.host_active == 1u) && (s.host_timeout_ms == 500u));
		CHECK(s.host_remaining_ms == 500u);
		tick += 499u;
		CHECK(status().host_remaining_ms == 1u);
		tick += 1u;
		CHECK(status().host_remaining_ms == 0u);
		CHECK(config(0u, 0u) == 1u);
		CHECK(status().host_remaining_ms == 0u);
	}
	CHECK(lock_faults == 0);
	return 0;
}

int main(int argc, char **argv)
{
	int test = (argc > 1) ? atoi(argv[1]) : -1;

	switch (test) {
	case 0: return case_timeout_enabled_under_host_control(1000u);
	case 1: return case_timeout_enabled_under_host_control(0x80001000u);
	/* Deadline past the tick wrap; deadline 0 exactly (a valid deadline, the
	 * timeout value is what enables it); change made at tick 0 + 10. */
	case 2: return case_timeout_enabled_under_host_control(0xFFFFFF00u) ||
			case_timeout_enabled_under_host_control(0u - 510u) ||
			case_timeout_enabled_under_host_control(0u);
	case 3: return case_timeout_disabled_under_host_control();
	case 4: return case_timeout_changed_under_host_control();
	case 5: return case_host_frame_still_rearms();
	case 6: return case_rejected_or_local_config_arms_nothing();
	case 7: return case_status_reports_the_rearmed_deadline();
	default:
		fprintf(stderr, "unknown case %d\n", test);
		return 2;
	}
}
