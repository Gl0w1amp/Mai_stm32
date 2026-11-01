/*
 * button.h
 *
 *  Created on: Aug 1, 2024
 *      Author: Qinh
 */

#ifndef INC_BUTTON_H_
#define INC_BUTTON_H_

#include "main.h"

extern uint8_t button[2];

typedef struct {
	uint32_t swallowed_count;	/* re-closures that opened again unreported */
	uint32_t delayed_count;		/* re-closures reported after the hold */
} button_reclosure_stats_t;

void button_init();
void button_scan();
void button_reclosure_stats_get(button_reclosure_stats_t *out);
#endif /* INC_BUTTON_H_ */
