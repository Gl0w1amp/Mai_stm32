/*
 * reset_guard.h
 *
 * Last-resort recovery: fault/assert paths record why and reset instead of
 * spinning forever, an independent watchdog catches hung tasks, and a retained
 * boot record stops either mechanism from turning into a reset loop.
 *
 * The Affine bootloader removes the RCC reset flags before it jumps here, so on
 * the real boot chain the cause is taken from the retained record: a pending
 * fault reason means FAULT, otherwise an "armed" marker (set before the
 * watchdog is started, cleared by reset_guard_prepare_intentional_reset())
 * means WATCHDOG, otherwise OTHER. RCC->CSR is authoritative only when it still
 * carries a flag (debugger start without the bootloader).
 *
 * Accepted false positive: an NRST press, or a brief power dip that SRAM
 * survives, while the watchdog is armed cannot be told from a watchdog reset
 * and is counted as WATCHDOG. Three in a row, each before its boot has run
 * healthy for 60 s, give one safe-mode boot (watchdog not started = the
 * behaviour before the reset guard existed), never a bootloader hand-off by
 * themselves: that needs a real reset_guard_fault() record on the boot that
 * reaches the limit.
 */

#ifndef INC_RESET_GUARD_H_
#define INC_RESET_GUARD_H_

#include <stdint.h>

/* reset_guard_info_t.last_reset_cause */
#define RESET_GUARD_CAUSE_OTHER           0u
#define RESET_GUARD_CAUSE_POWER_ON        1u
#define RESET_GUARD_CAUSE_PIN             2u
#define RESET_GUARD_CAUSE_SOFTWARE        3u
#define RESET_GUARD_CAUSE_WATCHDOG        4u
#define RESET_GUARD_CAUSE_FAULT           5u

/* reset_guard_fault() reasons; 0 means no fault is pending. The exception
 * values 1..4 are also hard-coded in the naked shims in stm32g4xx_it.c. */
#define RESET_GUARD_FAULT_NONE            0u
#define RESET_GUARD_FAULT_HARDFAULT       1u
#define RESET_GUARD_FAULT_MEMMANAGE       2u
#define RESET_GUARD_FAULT_BUSFAULT        3u
#define RESET_GUARD_FAULT_USAGEFAULT      4u
#define RESET_GUARD_FAULT_NMI             5u
#define RESET_GUARD_FAULT_ERROR_HANDLER   6u
#define RESET_GUARD_FAULT_ASSERT          7u
#define RESET_GUARD_FAULT_STACK_OVERFLOW  8u
#define RESET_GUARD_FAULT_MALLOC_FAILED   9u
#define RESET_GUARD_FAULT_UNKNOWN         10u

/* One check-in bit per supervised task. */
#define RESET_GUARD_TASK_TOUCH            0x01u
#define RESET_GUARD_TASK_BUTTON           0x02u
#define RESET_GUARD_TASK_COMMAND          0x04u
#define RESET_GUARD_TASK_LED              0x08u
#define RESET_GUARD_TASK_USBTX            0x10u
#define RESET_GUARD_TASK_ALL              0x1Fu

typedef struct {
	uint8_t last_reset_cause;
	uint8_t last_fault_reason;
	/* Unhealthy resets in a row including the one that caused this boot. */
	uint8_t consecutive_unhealthy;
	uint8_t watchdog_running;
	uint8_t safe_mode;
	uint32_t last_fault_pc;
	uint32_t last_fault_lr;
} reset_guard_info_t;

/* Call once, early in main(), after the DFU request check. May not return:
 * a fault loop is handed to the Affine bootloader. */
void reset_guard_boot(void);

/* Task context only. */
void reset_guard_checkin(uint8_t task_bit);
void reset_guard_supervise(uint32_t now);

/* Any context, interrupts on or off, scheduler running or not. */
void reset_guard_fault(uint8_t reason, uint32_t pc, uint32_t lr) __attribute__((noreturn));
void reset_guard_assert_failed(void) __attribute__((noreturn));

/* Call as the last statement before every intentional NVIC_SystemReset().
 * Disables interrupts and never re-enables them; returns so the caller can
 * reset. Task context or pre-scheduler. A reset without it is counted as a
 * watchdog reset once the watchdog is armed (fail-safe: safe mode at worst). */
void reset_guard_prepare_intentional_reset(void);

void reset_guard_get_info(reset_guard_info_t *out);

#endif /* INC_RESET_GUARD_H_ */
