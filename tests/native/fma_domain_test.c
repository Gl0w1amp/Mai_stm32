/* Sweeps the B/C/E baseline update over its whole input domain in each float
 * evaluation order the replay knows (tools/touch_trace/replay.py FMA_MODES,
 * spliced below as FMA_FUSED_BASELINE / FMA_FUSED_RAW / FMA_UNFUSED of b and
 * raw) and compares the truncated result with the exact one.
 *
 * The exact value is 0.8f*b + 0.2f*raw = (4b + raw)/5 + e with 0 < e < 0.001
 * (both float constants round up), so its truncation is (4b + raw) / 5 in
 * integer arithmetic. A fraction of 1/5..4/5 is far from any integer, so only
 * raw == b (mod 5) could ever truncate differently; those are swept for every
 * b in 1..65535 and every raw up to the largest the firmware updates with
 * (b + 599; the B/E limit is 600), the others on a stride. Prints the number
 * of differing pairs per order. */
#include <stdint.h>
#include <stdio.h>

/* FIRMWARE_MODULE */

int main(void)
{
	unsigned long long pairs = 0, bad[3] = {0, 0, 0};

	for (uint32_t b = 1u; b <= 65535u; b++) {
		uint32_t hi = b + 599u > 65535u ? 65535u : b + 599u;
		for (uint32_t raw = b % 5u; raw <= hi; raw += 5u) {
			uint32_t exact = (4u * b + raw) / 5u;
			uint16_t got[3] = {
				(uint16_t)(uint32_t)(FMA_FUSED_BASELINE(b, raw)),
				(uint16_t)(uint32_t)(FMA_FUSED_RAW(b, raw)),
				(uint16_t)(uint32_t)(FMA_UNFUSED(b, raw)),
			};
			pairs++;
			for (int k = 0; k < 3; k++) {
				bad[k] += got[k] != exact;
			}
		}
		for (uint32_t raw = (b * 7u) % 13u; raw <= hi; raw += 13u) {
			uint32_t exact = (4u * b + raw) / 5u;
			pairs++;
			bad[0] += (uint16_t)(uint32_t)(FMA_FUSED_BASELINE(b, raw)) != exact;
			bad[1] += (uint16_t)(uint32_t)(FMA_FUSED_RAW(b, raw)) != exact;
			bad[2] += (uint16_t)(uint32_t)(FMA_UNFUSED(b, raw)) != exact;
		}
	}
	printf("%llu %llu %llu %llu\n", pairs, bad[0], bad[1], bad[2]);
	return 0;
}
