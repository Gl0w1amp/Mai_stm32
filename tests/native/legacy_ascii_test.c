/* The game's legacy maimai ASCII touch-panel init, pushed through the REAL CDC
 * byte-stream parser + command queue (serial_protocol.c), the REAL
 * serial_commands_process_legacy_ascii() and, on revisions that have one, the
 * REAL serial_cdc_tx_enqueue_high() routing helper. Only the two USB sinks are
 * fakes that record which endpoint the bytes were queued for. */
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"line %d: %s\n",__LINE__,#x); return 1; } } while(0)

static uint32_t __get_PRIMASK(void) { return 0u; }
static void __disable_irq(void) {}
static void __enable_irq(void) {}
#ifdef NEED_CRITICAL_SECTION
static uint32_t critical_section_enter(void) { return 0u; }
static void critical_section_exit(uint32_t p) { (void)p; }
#endif
#ifdef NEED_CHECKSUM_HELPER
static uint8_t serial_checksum_sum(const uint8_t *d, uint8_t n)
{ uint8_t s = 0; for (uint8_t i = 0; i < n; i++) s += d[i]; return s; }
#endif
#ifdef NEED_CALIB_CANCEL
static void capsense_calibration_request_cancel(void) {}
#endif

/* The COM port the game reads (CDC IN) and the vendor HID IN it never reads. */
static uint8_t cdc_last[16], cdc_last_len;
static unsigned cdc_count, vendor_count;
uint8_t usb_reporter_cdc_enqueue_high(const uint8_t *buf, uint16_t len)
{
	cdc_count++; cdc_last_len = (uint8_t)(len < sizeof cdc_last ? len : sizeof cdc_last);
	memcpy(cdc_last, buf, cdc_last_len); return 1u;
}
uint8_t usb_reporter_vendor_hid_enqueue(const uint8_t *buf, uint16_t len)
{ (void)buf; (void)len; vendor_count++; return 1u; }

volatile uint8_t touch_scan_flag = 0;
uint8_t player = 1;

/* {STAT} {HALT} {RSET} also end debug mode; it stays off in this fixture, so
 * what leaving it would touch is only stubbed. */
volatile uint8_t debug_flag = 0;
volatile uint8_t debug_stream_mode = 0;
#define LED_MODE_AUTO 0u
static uint32_t HAL_GetTick(void) { return 0u; }
static void mai2_hid_raw_debug_reset(void) {}
static uint8_t LED_StateLock(void) { return 1u; }
static void LED_StateUnlock(void) {}
static uint8_t LED_SetMode(uint8_t mode, uint32_t now) { (void)mode; (void)now; return 1u; }

/* FIRMWARE_MODULE */

/* CDC_Receive() -> ISR ring; Command_Task() -> drain, parse, queue, dispatch. */
static int host_writes(const uint8_t *cmd, uint16_t len)
{
	serial_frame_t f; int dispatched = 0;
	(void)serial_command_feed_isr_transport(cmd, len, SERIAL_COMMAND_TRANSPORT_CDC);
	(void)serial_command_drain_rx_stream();
	while (serial_command_pop(&f)) {
		if ((f.len != 0u) && (f.data[0] == 0xFFu)) return -1;
		serial_commands_process_legacy_ascii(f.data, f.len); dispatched++;
	}
	return dispatched;
}
/* One command, paced on its echo as the game does: exactly one 6-byte "(....)"
 * echo of the same 4 characters, on the COM port, nothing on vendor HID. */
static int expect_echo_on_com(const uint8_t *cmd)
{
	unsigned cdc = cdc_count, vendor = vendor_count;
	CHECK(host_writes(cmd, 6) == 1);
	CHECK(vendor_count == vendor);
	CHECK(cdc_count == cdc + 1u && cdc_last_len == 6u);
	CHECK(cdc_last[0] == '(' && cdc_last[5] == ')' && memcmp(cdc_last + 1, cmd + 1, 4) == 0);
	return 0;
}
int main(int argc, char **argv)
{
	int test = atoi(argv[1]);
	serial_command_init();
	if (test == 0) {
		/* What the game sends at start-up (segatools mai2hook/touch.c decodes the
		 * same framing): reset, halt, then ratio and sensitivity for each of the
		 * 34 sensors 0x41..0x62, then {STAT}. Without the echoes the game retries
		 * 3 x 3 s, reports the touch sensor BAD and stops with error 3300/3301:
		 * v1.3.0..v1.4.1 queued them on vendor HID. */
		CHECK(host_writes((const uint8_t *)"{RSET}", 6) == 1 && cdc_count == 0 && vendor_count == 0);
		CHECK(host_writes((const uint8_t *)"{HALT}", 6) == 1 && cdc_count == 0 && vendor_count == 0);
		CHECK(touch_scan_flag == 0);
		for (int side = 0; side < 2; side++) {
			for (int pass = 0; pass < 2; pass++) {
				for (uint8_t s = 0x41; s <= 0x62; s++) {
					uint8_t c[6] = { '{', side ? 'R' : 'L', s, pass ? 'k' : 'r', pass ? 0x1E : 0x32, '}' };
					if (expect_echo_on_com(c)) { fprintf(stderr, "command %.6s\n", (const char *)c); return 1; }
				}
			}
		}
		CHECK(cdc_count == 136u && vendor_count == 0);
		CHECK(host_writes((const uint8_t *)"{STAT}", 6) == 1 && touch_scan_flag == 1);
		CHECK(cdc_count == 136u && vendor_count == 0);
		/* {HALT} stops the stream again. */
		CHECK(host_writes((const uint8_t *)"{HALT}", 6) == 1 && touch_scan_flag == 0);
	} else if (test == 1) {
		/* The COM port delivers bytes in arbitrary chunks. */
		static const uint8_t c[6] = { '{', 'L', 'A', 'r', '2', '}' };
		for (int i = 0; i < 5; i++) CHECK(host_writes(c + i, 1) == 0 && cdc_count == 0);
		CHECK(host_writes(c + 5, 1) == 1);
		CHECK(cdc_count == 1 && vendor_count == 0 && memcmp(cdc_last, "(LAr2)", 6) == 0);
	} else {
		fprintf(stderr, "unknown case %d\n", test); return 2;
	}
	return 0;
}
