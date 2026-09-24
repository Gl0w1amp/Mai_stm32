/*
 * usb_sof_sync.h
 *
 * Puts every UsbTx_Task pass at a fixed point of the USB frame. The host polls
 * each interrupt IN endpoint once per frame, early in the frame. A pass on the
 * RTOS tick (HSI-clocked, 600-960 ppm off the host) drifted across those polls:
 * whenever it ran just after a poll, what it submitted waited a whole frame and
 * the next pass found the endpoint still busy, so MI_05 and MI_01 lost every
 * other slot for 60-265 ms every ~1.3 s. Each SOF now restarts TIM7 as a
 * one-shot, and its update wakes UsbTx_Task mid-frame: whatever a pass submits
 * is collected by the next frame's polls, before the next pass looks.
 */

#ifndef INC_USB_SOF_SYNC_H_
#define INC_USB_SOF_SYNC_H_

#include <stdint.h>

/* Compile-time kill switch. 0 brings back the 1 ms osDelay pass. */
#ifndef USB_SOF_SYNC_ENABLE
#define USB_SOF_SYNC_ENABLE 1
#endif

/* Pass positions after SOF, in microseconds, tried in this order (see
 * usb_reporter_pass_begin for when the next one is taken). The first is late
 * in the frame: a report submitted there reaches the host at the next frame's
 * poll, a few hundred microseconds later. */
#define USB_SOF_SYNC_POSITIONS 3u

#if USB_SOF_SYNC_ENABLE

/* Before the scheduler starts, with the task the passes wake. */
void usb_sof_sync_start(void *usbtx_task);

/* USB ISR (HAL_PCD_SOFCallback) and TIM7 ISR (HAL_TIM_PeriodElapsedCallback). */
void usb_sof_sync_on_sof_isr(void);
void usb_sof_sync_on_timer_isr(void);

/* UsbTx_Task: blocks until the next pass. Returns 1 when a SOF placed it and
 * stores that SOF's count in *frame_out; 0 after the fallback timeout (no SOF:
 * suspended, detached, not yet enumerated). */
uint8_t usb_sof_sync_wait(uint32_t *frame_out);

/* UsbTx_Task: move the pass to the next position. */
void usb_sof_sync_next_position(void);
uint8_t usb_sof_sync_position(void);

#endif /* USB_SOF_SYNC_ENABLE */

#endif /* INC_USB_SOF_SYNC_H_ */
