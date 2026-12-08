/*

 * capsense_internal.h

 *

 * Internal state and helper declarations shared by capsense modules.

 */

#ifndef INC_CAPSENSE_INTERNAL_H_

#define INC_CAPSENSE_INTERNAL_H_

#include "capsense.h"

#include "flash.h"

#include "debug_mode.h"

#include <stdint.h>

#define CAPSENSE_BASELINE_VARIANCE_A 1000

#define CAPSENSE_BASELINE_VARIANCE_B 600

#define CAPSENSE_BASELINE_VARIANCE_C 500

#define CAPSENSE_BASELINE_VARIANCE_E 600

#define CAPSENSE_BASELINE_COOLDOWN_FRAMES 8

#define CAPSENSE_BASELINE_RISE_MARGIN 128

#define CAPSENSE_BASELINE_RISE_NUMERATOR 1

#define CAPSENSE_BASELINE_RISE_DENOMINATOR 50

#define CAPSENSE_BASELINE_FALL_NUMERATOR 1

#define CAPSENSE_BASELINE_FALL_DENOMINATOR 5

/* Hold-block (A/D) idle baseline, see capsense_update_idle_baseline(): the
 * counts per frame it climbs towards a raw above RISE_MARGIN (and under half
 * the zone's threshold) while no channel is touched. */
#define CAPSENSE_BASELINE_RECOVER_STEP 1

#define CAPSENSE_TOUCH_ENTER_CONFIRM_SAMPLES 1

#define CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES 2

#define CAPSENSE_LONG_HOLD_RELEASE_CONFIRM_SAMPLES 7

#define CAPSENSE_LONG_HOLD_PROTECT_DURATION 40

#define CAPSENSE_POST_RELEASE_INHIBIT_FRAMES 2

#define CAPSENSE_SHORT_RELEASE_NUMERATOR 1

#define CAPSENSE_SHORT_RELEASE_DENOMINATOR 2

#define CAPSENSE_DYNAMIC_FOLLOW_RISE_NUMERATOR 1

#define CAPSENSE_DYNAMIC_FOLLOW_RISE_DENOMINATOR 2

#define CAPSENSE_DYNAMIC_FOLLOW_FALL_NUMERATOR 1

#define CAPSENSE_DYNAMIC_FOLLOW_FALL_DENOMINATOR 4

#define CAPSENSE_DYNAMIC_FOLLOW_CAP_NUMERATOR 7

#define CAPSENSE_DYNAMIC_FOLLOW_CAP_DENOMINATOR 8

/* A/D release tail. Bit 7 of the rearm counter marks a zone released on a
 * relative drop while its delta may still be above the enter threshold (a
 * finger lifting off decays over several ~14 ms PSoC frames). Until the delta
 * is back at or under the threshold, the zone enters again only on a rise of
 * more than TAIL_RISE_NUMERATOR/TAIL_RISE_DENOMINATOR x threshold above the
 * lowest delta since the release, so a decaying tail cannot re-trigger. */
#define CAPSENSE_REARM_TAIL 0x80

#define CAPSENSE_TAIL_RISE_NUMERATOR 1

#define CAPSENSE_TAIL_RISE_DENOMINATOR 4

#define CAPSENSE_DEBUG_FOCUS_FLOAT_COUNT 6u

#define CAPSENSE_DEBUG_RAW_FLOAT_COUNT 34u

#define CAPSENSE_DEBUG_STREAM_CHUNK_FLOAT_COUNT 15u

#define CAPSENSE_DEBUG_VOFA_TAIL_SIZE 4u

#define CAPSENSE_DEBUG_RAW_MIN_INTERVAL_MS 12u

#define CAPSENSE_DEBUG_RAW_PACKET_COUNT 3u

#define CAPSENSE_UART_FRAME_SIZE 70u

#define CAPSENSE_UART_STREAM_BUFFER_SIZE 512u

/* 0: conservative auto detection; 1: checksum layout; 2: legacy layout.
 * A board-specific build can select a known protocol when its idle frames are
 * byte-for-byte valid in both layouts. Never infer a layout from a checksum
 * collision alone. */
#ifndef CAPSENSE_UART_PROTOCOL_HINT
#define CAPSENSE_UART_PROTOCOL_HINT 0u
#endif
#if CAPSENSE_UART_PROTOCOL_HINT > 2
#error "CAPSENSE_UART_PROTOCOL_HINT must be 0, 1 or 2"
#endif

/* Auto-detection tie-break for frames that are valid in BOTH layouts. They are
 * consumed unpublished, but a checksum sensor whose channel-0 low byte is stuck
 * at 0 (dead channel) emits nothing else and would stay offline forever.
 * A legacy frame carries no checksum: its byte 69 is sensor payload, so equalling
 * the 8-bit sum of the other 69 bytes is a ~1/256 coincidence per frame (~2/256
 * allowing the rolling form). For INDEPENDENT frames this many consecutive
 * collisions in one checksum form leave a legacy stream at most (2/256)^8 = 2^-56.
 * Idle frames are not independent, so the run only counts what a near-static
 * legacy stream cannot produce:
 * - Identical repeats are not evidence: a static legacy idle frame that happens
 *   to collide never gets past 1, however long it repeats.
 * - Neither is a return to the value before the last one. The last channel (its
 *   high byte is byte 69 in the offset-2 layout) dithering 1 LSB across a byte
 *   boundary (0xB000 <-> 0xAFFF) moves byte 69 and the sum together: both states
 *   collide in the plain form, every frame brings a "new" sum, and counting that
 *   alone locked a legacy sensor as checksum after 8 frames (touch case 9). One
 *   dithering channel reaches only those two colliding states, so a frame
 *   advances the run only if its sum differs from BOTH of the last two distinct
 *   sums.
 * - In the rolling form the sum equals the CHANGE of byte 69, so the same carry
 *   offers three sums (0, 0xFF, 1) and, with a second channel dithering in step,
 *   always a third distinct one. Byte 69 itself still has only its two values,
 *   so it must differ from both of its last two distinct values as well (in the
 *   plain form that is the same condition: sum == byte 69). A third value means
 *   the last channel moved > 256 counts, i.e. a touch and independent frames.
 * - A frame that shares no checksum form with the run restarts it (a legacy
 *   stream whose byte 69 holds still can only alternate plain/rolling). */
#define CAPSENSE_AMBIGUOUS_CHECKSUM_LOCK_FRAMES 8u

#define CAPSENSE_LINK_STALE_RELEASE_MS 400u

typedef enum {

	CAPSENSE_HOLD_STATE_IDLE = 0,

	CAPSENSE_HOLD_STATE_ACTIVE = 1,

	CAPSENSE_HOLD_STATE_RELEASE_CONFIRM = 2

} capsense_hold_state_t;

typedef union {

	float raw_data_fl[CAPSENSE_DEBUG_STREAM_CHUNK_FLOAT_COUNT];

	uint8_t raw_data_u8[CAPSENSE_DEBUG_STREAM_CHUNK_FLOAT_COUNT * sizeof(float)];

} vofa_debug_chunk_t;

extern packet_capsense_t capsense_rx_touch;

extern uint16_t capsense_hold_duration[16];

extern uint16_t capsense_freeze[CAPSENSE_CHANNEL_COUNT];

extern uint16_t capsense_baseline[CAPSENSE_CHANNEL_COUNT];

extern uint16_t capsense_hold_release_level[16];

extern uint8_t capsense_hold_state[16];

extern volatile uint8_t capsense_protocol_version;

extern uint8_t capsense_checksum_last;

extern uint8_t capsense_legacy_payload_offset;

extern volatile uint8_t capsense_protocol1_confirm_count;
extern volatile uint8_t capsense_protocol2_confirm_count;
extern volatile uint8_t capsense_ambiguous_streak;
extern uint8_t capsense_ambiguous_last_sum;
extern uint8_t capsense_ambiguous_prev_sum;
extern uint8_t capsense_ambiguous_prev_byte69;
extern uint8_t capsense_ambiguous_forms;

extern volatile uint32_t capsense_frame_counter;

extern capsense_uart_stats_t capsense_uart_stats;

extern capsense_debug_stats_t capsense_debug_stats;

extern volatile uint32_t capsense_last_good_frame_tick;

extern volatile uint32_t capsense_last_real_frame_tick;

extern volatile uint32_t capsense_last_error_tick;

extern volatile uint8_t capsense_reset_pending;

uint8_t capsense_channel_for_logical(uint8_t logical_index);

uint8_t capsense_hold_index_for_logical(uint8_t logical_index);

uint16_t capsense_release_threshold(uint16_t enter_threshold);

uint8_t capsense_restart_uart4_rx(void);

#endif /* INC_CAPSENSE_INTERNAL_H_ */

