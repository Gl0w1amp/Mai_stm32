/*
 * button.c
 *
 *  Created on: Aug 1, 2024
 *      Author: Qinh
 */
#include "button.h"
#include "gpio.h"
#include "cmsis_os.h"
#include <stdbool.h>

/* Re-closure filter. A pressed key often closes again shortly after it opens:
 * in the 2026 field traces 97 % of the closures 9-21 ms after an opening last at
 * most 15 ms. A few real re-presses land there too, so a closure within the window
 * after an opening is not dropped outright: it is reported once it has held for
 * the hold time, and dropped only if it opens first. Every other press and every
 * release pass on the scan that sees them.
 * Counted in scans, one per Button_Task pass (3 ms), because HAL_GetTick loses
 * time across a flash write. */
#define BUTTON_SCAN_MS 3u
#define BUTTON_RECLOSE_WINDOW_SCANS (21u / BUTTON_SCAN_MS)
#define BUTTON_RECLOSE_HOLD_SCANS (18u / BUTTON_SCAN_MS)
#define BUTTON_RING_COUNT 8u
#define BUTTON_FUNCTION_COUNT 6u
#define BUTTON_CHANNEL_COUNT (BUTTON_RING_COUNT + BUTTON_FUNCTION_COUNT)

typedef enum {
	BUTTON_FILTER_IDLE = 0,		/* open, a closure is a press */
	BUTTON_FILTER_PRESSED,		/* closed and reported */
	BUTTON_FILTER_WINDOW,		/* open, a closure is a re-closure */
	BUTTON_FILTER_HOLD		/* closed, not reported yet */
} button_filter_state_t;

static float button_init_state[8];
uint8_t button[2];
bool button_disable_flag = false;
static uint8_t button_filter_state[BUTTON_CHANNEL_COUNT];
static uint8_t button_filter_scans[BUTTON_CHANNEL_COUNT];
/* Button_Task writes, Command_Task reads; each is one aligned word. */
static volatile uint32_t button_reclosure_swallowed;
static volatile uint32_t button_reclosure_delayed;

void button_init(){
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	uint8_t button_flag = 0;
	for(uint8_t i =0;i<8;i++){
		button_init_state[i] = HAL_GPIO_ReadPin(GPIOA,(1 << i));
		if(button_init_state[i]){
			GPIO_InitStruct.Pin |= (1 << i);
		}
	}
	if(GPIO_InitStruct.Pin != 0){
		HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
		osDelay(10);
	}

	button_flag = 0;
	for(uint8_t i =0;i<8;i++){
		button_flag |= HAL_GPIO_ReadPin(GPIOA,(1 << i));
	}
	if((button_flag == 0) && (GPIO_InitStruct.Pin == 0xff)){
		button_disable_flag = true;
	}
}

/* One scan of one channel; returns whether it reports as pressed. */
static uint8_t button_filter_step(uint8_t channel, uint8_t closed){
	uint8_t *state = &button_filter_state[channel];
	uint8_t *scans = &button_filter_scans[channel];

	switch(*state){
	case BUTTON_FILTER_PRESSED:
		if(!closed){
			*state = BUTTON_FILTER_WINDOW;
			*scans = 0;
		}
		break;
	case BUTTON_FILTER_WINDOW:
		if(closed){
			*state = BUTTON_FILTER_HOLD;
			*scans = 0;
		}else if(++(*scans) >= BUTTON_RECLOSE_WINDOW_SCANS){
			*state = BUTTON_FILTER_IDLE;
		}
		break;
	case BUTTON_FILTER_HOLD:
		if(!closed){
			button_reclosure_swallowed++;
			*state = BUTTON_FILTER_WINDOW;
			*scans = 0;
		}else if(++(*scans) >= BUTTON_RECLOSE_HOLD_SCANS){
			button_reclosure_delayed++;
			*state = BUTTON_FILTER_PRESSED;
		}
		break;
	default:
		if(closed){
			*state = BUTTON_FILTER_PRESSED;
		}
		break;
	}
	return (*state == BUTTON_FILTER_PRESSED) ? 1u : 0u;
}

void button_scan(){
	uint8_t raw_ring = 0;
	uint8_t raw_function = 0;
	uint8_t tmp;
	if(!button_disable_flag){
		for(uint8_t i =0;i<8;i++){
			tmp = HAL_GPIO_ReadPin(GPIOA,(1 << i));
			if(tmp != button_init_state[i]){
				raw_ring |= (1 << i);
			}
		}
	}
	if(!HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_4)){
		raw_function = raw_function | 1;
	}
	if(!HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)){
		raw_function = raw_function | (1 << 1);
	}
	if(!HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_1)){
		raw_function = raw_function | (1 << 2);
	}
	if(!HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_2)){
		raw_function = raw_function | (1 << 3);
	}
	if(!HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_10)){
		raw_function = raw_function | (1 << 4);
	}
	if(!HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_11)){
		raw_function = raw_function | (1 << 5);
	}

	button[0] = 0;
	for(uint8_t i =0;i<BUTTON_RING_COUNT;i++){
		if(button_filter_step(i,(uint8_t)((raw_ring >> i) & 1u))){
			button[0] |= (1 << i);
		}
	}
	button[1] = 0;
	for(uint8_t i =0;i<BUTTON_FUNCTION_COUNT;i++){
		if(button_filter_step((uint8_t)(BUTTON_RING_COUNT + i),(uint8_t)((raw_function >> i) & 1u))){
			button[1] |= (1 << i);
		}
	}

	if(button[0] || button[1]){
		Board_ButtonActivityLed_Set(1u);
	}else{
//		HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,0);
	}
	return;
}

void button_reclosure_stats_get(button_reclosure_stats_t *out){
	if(out == NULL){
		return;
	}
	out->swallowed_count = button_reclosure_swallowed;
	out->delayed_count = button_reclosure_delayed;
}
