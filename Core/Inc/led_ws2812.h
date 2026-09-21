#ifndef INC_LED_WS2812_H_
#define INC_LED_WS2812_H_

#include <stdint.h>
#include "tim.h"
#include "led_types.h"

void LED_set(uint8_t led_no,uint8_t r,uint8_t g,uint8_t b);
void LED_refresh();
void LED_ServiceRefresh(void);
void led_ws2812_notify_dma_complete(void);
void led_ws2812_reset(void);

/* WS2812 DMA recovery counters since boot (led_ws2812_reset() keeps them).
 * recovery_count includes timeout_recovery_count; the remainder are recoveries
 * of a flagged error. Lock-free read, callable from any task. */
typedef struct {
	uint32_t dma_error_count;        /* TIM3 CH2 DMA transfer-error interrupts */
	uint32_t recovery_count;         /* completed stop/clear/re-arm sequences */
	uint32_t timeout_recovery_count; /* of those: completion never arrived */
} led_ws2812_recovery_stats_t;

void led_ws2812_recovery_stats_get(led_ws2812_recovery_stats_t *out);

#endif /* INC_LED_WS2812_H_ */
