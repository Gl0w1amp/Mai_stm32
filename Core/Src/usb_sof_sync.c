/*
 * usb_sof_sync.c
 *
 * SOF-placed UsbTx passes: see usb_sof_sync.h.
 */

#include "usb_sof_sync.h"

#if USB_SOF_SYNC_ENABLE

#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "critical_section.h"

/* TIM7 counts microseconds from the 168 MHz APB1 timer clock (tim.c's CubeMX
 * prescaler of 1680-1 assumes the same clock). */
#define USB_SOF_SYNC_TIM_PRESCALER (168u - 1u)
/* No SOF for this long: the pass runs anyway. Two ticks, so a SOF-placed pass
 * that comes every millisecond never races the timeout. */
#define USB_SOF_SYNC_FALLBACK_TICKS 2u

static const uint16_t usb_sof_sync_delay_us[USB_SOF_SYNC_POSITIONS] = {
	800u, 133u, 467u
};

static TaskHandle_t usb_sof_sync_task;
static volatile uint32_t usb_sof_sync_sof_count;
static volatile uint32_t usb_sof_sync_pass_frame;
static volatile uint8_t usb_sof_sync_pass_pending;
static volatile uint8_t usb_sof_sync_pos;

/* One-shot, update interrupt only on the overflow (URS), so the UG that loads
 * the prescaler raises nothing. The delay is loaded at every SOF (ARR is not
 * preloaded), so a new position takes effect at the next frame. */
#define USB_SOF_SYNC_CR1 (TIM_CR1_OPM | TIM_CR1_URS)

void usb_sof_sync_start(void *usbtx_task)
{
	usb_sof_sync_task = (TaskHandle_t)usbtx_task;
	TIM7->CR1 = 0u;
	TIM7->DIER = 0u;
	TIM7->PSC = USB_SOF_SYNC_TIM_PRESCALER;
	TIM7->CR1 = USB_SOF_SYNC_CR1;
	TIM7->ARR = (uint32_t)usb_sof_sync_delay_us[0] - 1u;
	TIM7->EGR = TIM_EGR_UG;
	TIM7->SR = 0u;
	TIM7->DIER = TIM_DIER_UIE;
}

void usb_sof_sync_on_sof_isr(void)
{
	usb_sof_sync_sof_count++;
	TIM7->CNT = 0u;
	TIM7->ARR = (uint32_t)usb_sof_sync_delay_us[usb_sof_sync_pos] - 1u;
	TIM7->CR1 = USB_SOF_SYNC_CR1 | TIM_CR1_CEN;
}

void usb_sof_sync_on_timer_isr(void)
{
	BaseType_t woken = pdFALSE;

	if (usb_sof_sync_task == NULL) {
		return;
	}
	usb_sof_sync_pass_frame = usb_sof_sync_sof_count;
	usb_sof_sync_pass_pending = 1u;
	vTaskNotifyGiveFromISR(usb_sof_sync_task, &woken);
	portYIELD_FROM_ISR(woken);
}

uint8_t usb_sof_sync_wait(uint32_t *frame_out)
{
	uint8_t synced;
	uint32_t primask;

	(void)ulTaskNotifyTake(pdTRUE, USB_SOF_SYNC_FALLBACK_TICKS);
	primask = critical_section_enter();
	synced = usb_sof_sync_pass_pending;
	usb_sof_sync_pass_pending = 0u;
	*frame_out = usb_sof_sync_pass_frame;
	critical_section_exit(primask);
	return synced;
}

/* Read by the next SOF interrupt. */
void usb_sof_sync_next_position(void)
{
	usb_sof_sync_pos = (uint8_t)((usb_sof_sync_pos + 1u) % USB_SOF_SYNC_POSITIONS);
}

uint8_t usb_sof_sync_position(void)
{
	return usb_sof_sync_pos;
}

#endif /* USB_SOF_SYNC_ENABLE */
