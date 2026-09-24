/*
 * touch_trace.h
 *
 * Opt-in play-time trace of the capsense signal chain on MI_05 (report ID
 * 0x31, mode 0x02): raw PSoC frames, touch decisions, algorithm checkpoints and
 * the configuration they ran under, while the game keeps playing. Recorded
 * only while a host holds a lease (command 0x2D on vendor HID). Without a lease
 * every endpoint sends exactly what it sent before this module existed.
 * Wire format: docs/touch-trace.md.
 */

#ifndef INC_TOUCH_TRACE_H_
#define INC_TOUCH_TRACE_H_

#include <stdint.h>

/* Compile-time kill switch. 0 removes the trace and the 0x2D command from the
 * image; nothing else changes. */
#ifndef TOUCH_TRACE_ENABLE
#define TOUCH_TRACE_ENABLE 1
#endif

#define TOUCH_TRACE_REPORT_SIZE 64u

/* Why a touch snapshot was published without a PSoC frame (PUBLISH record). */
#define TOUCH_TRACE_PUB_STALE 1u
#define TOUCH_TRACE_PUB_RESET 2u

/* Causes of a sync point (CFG_SHEET sync_reason). LOSS only marks a pending
 * loss resumption inside the firmware and is never sent: a loss resumes with a
 * checkpoint, and RECORDS_LOST on the frame reports it. */
#define TOUCH_TRACE_SYNC_LEASE_START 0x01u
#define TOUCH_TRACE_SYNC_RESYNC 0x02u
#define TOUCH_TRACE_SYNC_CONFIG 0x04u
#define TOUCH_TRACE_SYNC_LOSS 0x08u

/* FRAME_B game_path bits: what the game-facing paths were doing when the
 * frame left, so a trace shows a debug stream or a missing heartbeat. */
#define TOUCH_TRACE_PATH_DEBUG 0x01u
#define TOUCH_TRACE_PATH_RAW_34 0x02u
#define TOUCH_TRACE_PATH_HEARTBEAT 0x04u
#define TOUCH_TRACE_PATH_TOUCH_SCAN 0x08u
#define TOUCH_TRACE_PATH_BENCHMARK_QUIET 0x10u
#define TOUCH_TRACE_PATH_CDC_HEARTBEAT 0x20u

#if TOUCH_TRACE_ENABLE

/* MI_05 counters the STATUS record reports. The first three exist only for the
 * trace and are kept by usb_reporter.c, which owns the touch endpoint; the rest
 * are low 16 bits of the mode-1 statistics. */
typedef struct {
	uint16_t trace_abort_total;
	uint16_t mode1_deferred_total;
	uint16_t mode1_stale_after_trace;
	uint16_t stale_drop_count;
	uint16_t touch_abort_count;
	uint16_t dropped_frames;
	uint16_t missed_collections;	/* SOF-placed passes, usb_reporter_pass_begin */
	uint8_t pass_flags;		/* bit0 SOF-placed pass, bits 1-2 position */
} touch_trace_usb_counters_t;

/* Capture state kept by the capsense modules for the trace. */
extern volatile uint32_t capsense_last_frame_us;	/* UART4 ISR: last accepted frame */
extern uint32_t capsense_published_frame_us;		/* latched at take, Touch_Task */
extern uint32_t capsense_published_isr_count;		/* capsense_frame_counter at take */
extern uint8_t capsense_published_frame_sim;		/* the taken frame came from the simulator */
extern uint8_t capsense_reset_epoch;
extern uint8_t capsense_stale_epoch;

/* Device microseconds from the HAL timebase; ISR- and task-safe. */
uint32_t touch_trace_now_us(void);

/* Command_Task (0x2D): start or refresh the lease; stop it. */
void touch_trace_lease_refresh(uint32_t now_ms, uint8_t ckpt_period,
		uint8_t sync_reason);
void touch_trace_lease_stop(void);

/* Touch_Task, after the game-facing publish of a frame / of a publish without
 * one. They are the only producers of the trace ring. */
void touch_trace_on_frame(void);
void touch_trace_on_nonframe_publish(uint8_t reason);

/* UsbTx_Task, every pass: the game_path bits now. A change makes a STATUS
 * due, so a trace of one-report frames (which carry none) still shows it. */
void touch_trace_note_game_path(uint8_t game_path);

/* UsbTx_Task: reports waiting; the next report to send (NULL: none), stamped
 * with the uncommitted trace_seq and the send time; commit after the submit
 * was accepted. */
uint8_t touch_trace_backlog(uint32_t now_ms);
uint8_t *touch_trace_prepare_send(uint8_t game_path,
		const touch_trace_usb_counters_t *usb);
void touch_trace_report_sent(void);

/* capsense_core.c: the complete algorithm state, CHECKPOINT payload bytes
 * 0..286 (docs/touch-trace.md). It lives there because the hold arrays are
 * file-static. */
void capsense_trace_export_state(uint8_t *out);
void capsense_trace_pack_touch_status(uint8_t *dst);

#endif /* TOUCH_TRACE_ENABLE */

#endif /* INC_TOUCH_TRACE_H_ */
