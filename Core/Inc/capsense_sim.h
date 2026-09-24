/*
 * capsense_sim.h
 *
 * Optional PSoC capsense frame simulator.
 */

#ifndef INC_CAPSENSE_SIM_H_
#define INC_CAPSENSE_SIM_H_

#include "capsense.h"
#include "touch_trace.h"
#include <stdint.h>

#ifndef CAPSENSE_SIMULATED_TOUCH_ENABLE
#define CAPSENSE_SIMULATED_TOUCH_ENABLE 0u
#endif

typedef struct {
	packet_capsense_t *rx_touch;
	volatile uint8_t *data_ready;
	volatile uint32_t *last_good_frame_tick;
	volatile uint32_t *frame_counter;
	uint32_t last_real_frame_tick;
	volatile uint8_t *protocol_version;
	capsense_uart_stats_t *uart_stats;
	const uint8_t *logical_to_channel;
#if TOUCH_TRACE_ENABLE
	/* Receive time of a generated frame for the touch trace, as the UART ISR
	 * stamps a real one; NULL = not wanted. Not tied to
	 * CAPSENSE_SIMULATED_TOUCH_ENABLE: build_firmware.ps1 -SimTouch rebuilds
	 * capsense_sim.c alone, and both files must agree on this layout. */
	volatile uint32_t *last_frame_us;
	uint32_t now_us;
#endif
} capsense_sim_context_t;

void capsense_sim_reset(uint32_t now);
void capsense_sim_maybe_generate(const capsense_sim_context_t *ctx,
		uint32_t now);
void capsense_sim_maybe_generate_buttons(uint8_t *button_bits, uint32_t now);
uint8_t capsense_sim_is_enabled(void);

#endif /* INC_CAPSENSE_SIM_H_ */
