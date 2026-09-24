/*
 * usb_reporter.h
 *
 * Central USB report scheduler for CDC and HID endpoints.
 */

#ifndef INC_USB_REPORTER_H_
#define INC_USB_REPORTER_H_

#include <stdint.h>

typedef struct {
	uint32_t high_enqueued_count;
	uint32_t low_enqueued_count;
	uint32_t high_drop_count;
	uint32_t low_drop_count;
	uint32_t tx_ok_count;
	uint32_t tx_busy_retry_count;
	uint32_t tx_fail_retry_count;
	uint32_t tx_giveup_count;
	uint32_t last_tx_latency_ms;
	uint32_t max_tx_latency_ms;
	uint32_t last_retry_count;
	uint32_t max_retry_count;
} usb_cdc_tx_stats_t;

typedef struct {
	uint32_t frame_start_count;
	uint32_t part_send_ok_count;
	uint32_t busy_retry_count;
	uint32_t not_ready_retry_count;
	uint32_t send_fail_count;
	uint32_t stale_drop_count;
	uint32_t last_frame_interval_ms;
	uint32_t max_frame_interval_ms;
	uint32_t last_part_latency_ms;
	uint32_t max_part_latency_ms;
	uint32_t dropped_frames;
	uint8_t pending;
	uint8_t part_index;
	uint8_t in_ready;
	uint8_t reserved;
} usb_touch_hid_stats_t;

/* Successful in-flight watchdog aborts per IN endpoint. Non-zero means a DataIn
 * completion was lost and the reporter had to flush the endpoint to un-wedge
 * it. Diagnostic only. Carried on the wire by the GET_RECOVERY_STATS (0x2C)
 * reply alone, in this field order; deliberately not part of any frozen frame
 * (the 0x19 / 0x29 stats replies keep their layout).
 * 0x2C has no reset form, but two legacy stats resets each clear one counter:
 * 0x19 01 (usb_reporter_cdc_stats_reset) zeroes cdc_abort_count and 0x29 01
 * (usb_reporter_touch_hid_stats_reset) zeroes touch_abort_count. The custom,
 * vendor and keyboard counters are only cleared by usb_reporter_reset(), i.e.
 * at boot. */
typedef struct {
	uint32_t cdc_abort_count;
	uint32_t custom_abort_count;
	uint32_t vendor_abort_count;
	uint32_t keyboard_abort_count;
	uint32_t touch_abort_count;
} usb_reporter_watchdog_stats_t;

uint8_t usb_reporter_init(void);
void usb_reporter_reset(void);
/* UsbTx_Task, right before usb_reporter_service(): how the coming pass was
 * placed (usb_sof_sync.h): synced = a SOF placed it, frame = that SOF's count,
 * position = usb_sof_sync_position(). Without this call the pass clock is the
 * HAL tick. Returns 1 when the passes should move to the next position: over
 * the last 1024 SOF-placed passes, more than a quarter of the MI_05 / MI_01
 * reports one pass submitted were still waiting at the next. */
uint8_t usb_reporter_pass_begin(uint8_t synced, uint32_t frame,
		uint8_t position);
/* heartbeat_active: a heartbeat from any transport (keyboard mapping).
 * cdc_heartbeat_active: a heartbeat that came in on the COM port (the binary
 * CDC live stream). */
void usb_reporter_service(uint8_t debug_flag, uint8_t debug_stream_mode,
		uint8_t heartbeat_active, uint8_t cdc_heartbeat_active,
		uint8_t touch_scan_enabled, uint8_t benchmark_quiet);

uint8_t usb_reporter_cdc_enqueue_high(const uint8_t *buf, uint16_t len);
uint8_t usb_reporter_cdc_enqueue_high_isr(const uint8_t *buf, uint16_t len);
uint8_t usb_reporter_cdc_enqueue_low(const uint8_t *buf, uint16_t len);
uint32_t usb_reporter_cdc_low_spaces_available(void);
void usb_reporter_cdc_stats_reset(void);
void usb_reporter_cdc_stats_snapshot(usb_cdc_tx_stats_t *stats_out,
		uint32_t *high_depth_out, uint32_t *low_depth_out);
void usb_reporter_touch_hid_stats_reset(void);
void usb_reporter_touch_hid_stats_snapshot(usb_touch_hid_stats_t *stats_out);
void usb_reporter_watchdog_stats_get(usb_reporter_watchdog_stats_t *out);

uint8_t usb_reporter_custom_hid_enqueue(const uint8_t *report, uint16_t len);
uint8_t usb_reporter_vendor_hid_enqueue(const uint8_t *report, uint16_t len);

void usb_reporter_notify_cdc_in_complete(uint8_t cdc_ch);
void usb_reporter_notify_custom_hid_in_complete(void);
void usb_reporter_notify_vendor_hid_in_complete(void);
void usb_reporter_notify_keyboard_hid_in_complete(void);
void usb_reporter_notify_touch_hid_in_complete(void);
void usb_reporter_notify_bus_reset_from_isr(void);

/* A program collected CDC IN within the last 500 ms: something reads the COM
 * port. Also keeps its expiry latched, so UsbTx_Task calls it every pass. */
uint8_t usb_reporter_cdc_reader_active(void);
/* A command reply queued on `transport` (serial_command_transport_t) has not
 * left yet: still queued, held for its endpoint, or waiting for its IN
 * completion. Command_Task only; see the definition. */
uint8_t usb_reporter_reply_pending(uint8_t transport);

/* Command replies go back on the transport their command came in on:
 * Command_Task names it before each dispatch, serial_cdc_tx_enqueue_high()
 * routes by it. */
void serial_reply_transport_set(uint8_t transport);
uint8_t serial_cdc_tx_enqueue_high(const uint8_t *buf, uint16_t len);
uint8_t serial_cdc_tx_enqueue_low(const uint8_t *buf, uint16_t len);
uint32_t serial_cdc_tx_low_spaces_available(void);
void usb_cdc_tx_stats_reset(void);
void usb_cdc_tx_stats_snapshot(usb_cdc_tx_stats_t *stats_out,
		uint32_t *high_depth_out, uint32_t *low_depth_out);

#endif /* INC_USB_REPORTER_H_ */
