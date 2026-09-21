/*
 * reset_guard.c
 *
 * See reset_guard.h. The decision logic works on a record / supervisor pointer
 * so tests/native/reset_guard_test.c can run it on the host; registers and the
 * retained RAM address appear only in the glue at the bottom of this file.
 */

#include "reset_guard.h"

#include "main.h"
#include "critical_section.h"
#include "dfu_jump.h"

/* 0x20007F00..0x20007FFF is outside every linker region of both this image and
 * the Affine bootloader (RAM LENGTH 0x7F00 in both), so neither startup code
 * nor a stack ever touches it. The word at 0x20007F00 is the DFU / bootloader
 * request marker (dfu_jump.c); stay clear of it, but stay next to it: same CCM
 * SRAM page, so the record shares the marker's field-proven retention across
 * NVIC_SystemReset(). */
#ifndef RESET_GUARD_RECORD_PTR
#define RESET_GUARD_RECORD_PTR ((volatile reset_guard_record_t *)0x20007F10UL)
#endif

/* Host tests override this to log the key sequence. */
#ifndef RESET_GUARD_IWDG_KEY
#define RESET_GUARD_IWDG_KEY(key) (IWDG->KR = (key))
#endif

#define RESET_GUARD_RECORD_MAGIC 0x5247u /* "RG" */

/* Bit 7 of the record's pending_fault_reason byte: "this boot started the
 * watchdog". Fault reasons are small, the byte is covered by the check word,
 * so the record stays 16 bytes. Every reader masks it out of the reason. */
#define RESET_GUARD_RECORD_ARMED 0x80u

/* The app only ever runs behind the Affine bootloader, whose jump path ends in
 * HAL_RCC_DeInit() -> RMVF: on the real boot chain RCC->CSR arrives here with
 * no reset flag at all. Flags are trusted whenever any is present (debugger
 * start without the bootloader, a bootloader that preserves them); with none,
 * the cause comes from the retained record instead. */
#define RESET_GUARD_CSR_RESET_FLAGS (RCC_CSR_OBLRSTF | RCC_CSR_PINRSTF | \
		RCC_CSR_BORRSTF | RCC_CSR_SFTRSTF | RCC_CSR_IWDGRSTF | \
		RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF)

/* Third unhealthy reset in a row stops trusting the recovery machinery. */
#define RESET_GUARD_UNHEALTHY_LIMIT 3u

/* LSI 32 kHz / 64 = 500 Hz; (1999 + 1) / 500 Hz = 4.0 s (3.7 s at the fastest
 * LSI corner). The longest legitimate gap between two full check-in rounds is
 * about 0.2 s (the DFU / bootloader hand-over delay in the command task, which
 * ends in a reset anyway); a settings flash erase stalls the CPU for ~40 ms. */
#define RESET_GUARD_IWDG_PRESCALER IWDG_PR_PR_2
#define RESET_GUARD_IWDG_RELOAD 1999u
#define RESET_GUARD_IWDG_SR_BUSY (IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU)
/* PR/RLR cross into the LSI domain in a few prescaled LSI cycles (~12 ms at
 * /64). Until the first reload the counter runs from its reset value (512 ms),
 * so this bound must stay well below that. */
#define RESET_GUARD_IWDG_SETTLE_MS 50u
/* Task init paths take ~1.2 s (two 1 s sleeps, one settings flash write). A
 * task still missing after this long is hung, not slow. */
#define RESET_GUARD_INIT_GRACE_MS 10000u

/* A full check-in round later than this is a missed window: the watchdog did
 * not fire, but the boot has not proven itself healthy either. */
#define RESET_GUARD_LATE_ROUND_MS 1000u
#define RESET_GUARD_HEALTHY_MS 60000u

#define RESET_GUARD_BOOT_NORMAL 0u
#define RESET_GUARD_BOOT_SAFE_MODE 1u
#define RESET_GUARD_BOOT_BOOTLOADER 2u

#define RESET_GUARD_PHASE_FIRST_PASS 0u
#define RESET_GUARD_PHASE_WAIT_ALL 1u
#define RESET_GUARD_PHASE_SETTLE 2u
#define RESET_GUARD_PHASE_RUN 3u

#define RESET_GUARD_ACT_CLEAR_MASK 0x01u
#define RESET_GUARD_ACT_START 0x02u
#define RESET_GUARD_ACT_FEED 0x04u
#define RESET_GUARD_ACT_MARK_HEALTHY 0x08u

typedef struct {
	uint16_t magic;
	uint8_t consecutive_unhealthy;
	uint8_t pending_fault_reason;
	uint32_t fault_pc;
	uint32_t fault_lr;
	uint32_t check;
} reset_guard_record_t;

_Static_assert(sizeof(reset_guard_record_t) == 16u,
		"retained record layout is fixed at 16 bytes");
_Static_assert(RESET_GUARD_FAULT_UNKNOWN < RESET_GUARD_RECORD_ARMED,
		"fault reasons share their byte with the armed marker");

typedef struct {
	uint8_t phase;
	uint8_t safe_mode;
	uint8_t healthy_marked;
	uint32_t phase_start_tick;
	uint32_t last_round_tick;
	uint32_t healthy_since_tick;
} reset_guard_supervisor_t;

static reset_guard_info_t reset_guard_info;
static reset_guard_supervisor_t reset_guard_supervisor;
static volatile uint8_t reset_guard_seen_mask;

static uint32_t reset_guard_record_check(const volatile reset_guard_record_t *rec)
{
	uint32_t head = ((uint32_t)rec->magic << 16) |
			((uint32_t)rec->consecutive_unhealthy << 8) |
			(uint32_t)rec->pending_fault_reason;

	return ~(head ^ rec->fault_pc ^ rec->fault_lr);
}

/* The region is never initialised, so after power-on it holds garbage; magic
 * plus complement check make that read as "no history" instead of a count. */
static uint8_t reset_guard_record_valid(const volatile reset_guard_record_t *rec)
{
	return (uint8_t)((rec->magic == RESET_GUARD_RECORD_MAGIC) &&
			(rec->check == reset_guard_record_check(rec)));
}

static void reset_guard_record_write(volatile reset_guard_record_t *rec,
		uint8_t unhealthy, uint8_t reason, uint32_t pc, uint32_t lr)
{
	/* The check goes last: a reset landing mid-update leaves a mismatch, which
	 * reads as "no history", never as a half-new record that still validates. */
	rec->magic = RESET_GUARD_RECORD_MAGIC;
	rec->consecutive_unhealthy = unhealthy;
	rec->pending_fault_reason = reason;
	rec->fault_pc = pc;
	rec->fault_lr = lr;
	rec->check = reset_guard_record_check(rec);
}

/* Only meaningful while at least one reset flag is set; the flag-less boot
 * behind the bootloader is classified from the record in
 * reset_guard_boot_apply(). */
static uint8_t reset_guard_classify(uint32_t csr, uint8_t fault_pending)
{
	/* Every internal reset also pulses NRST (PINRSTF) and the flags accumulate
	 * until removed, so the order matters: a power event outranks everything
	 * (RAM history is void), a watchdog flag outranks the software flag. */
	if ((csr & RCC_CSR_BORRSTF) != 0u) {
		return RESET_GUARD_CAUSE_POWER_ON;
	}
	if ((csr & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF)) != 0u) {
		return RESET_GUARD_CAUSE_WATCHDOG;
	}
	if ((csr & RCC_CSR_SFTRSTF) != 0u) {
		/* Intentional resets (commands, role change, bootloader hand-over) are
		 * plain NVIC_SystemReset() calls; only reset_guard_fault() leaves a
		 * pending reason behind. */
		return (fault_pending != 0u) ? RESET_GUARD_CAUSE_FAULT : RESET_GUARD_CAUSE_SOFTWARE;
	}
	if ((csr & RCC_CSR_PINRSTF) != 0u) {
		return RESET_GUARD_CAUSE_PIN;
	}
	return RESET_GUARD_CAUSE_OTHER;
}

static uint8_t reset_guard_boot_apply(volatile reset_guard_record_t *rec,
		uint32_t csr, reset_guard_info_t *info)
{
	uint8_t unhealthy = 0u;
	uint8_t reason = RESET_GUARD_FAULT_NONE;
	uint8_t armed = 0u;
	uint32_t pc = 0u;
	uint32_t lr = 0u;
	uint8_t cause;

	if (reset_guard_record_valid(rec) != 0u) {
		unhealthy = rec->consecutive_unhealthy;
		armed = (uint8_t)(rec->pending_fault_reason & RESET_GUARD_RECORD_ARMED);
		reason = (uint8_t)(rec->pending_fault_reason & (uint8_t)~RESET_GUARD_RECORD_ARMED);
		pc = rec->fault_pc;
		lr = rec->fault_lr;
	}

	if ((csr & RESET_GUARD_CSR_RESET_FLAGS) != 0u) {
		cause = reset_guard_classify(csr, (uint8_t)(reason != RESET_GUARD_FAULT_NONE));
	} else if (reason != RESET_GUARD_FAULT_NONE) {
		/* Flags already removed by the bootloader: reset_guard_fault() is the
		 * only writer of a reason, and it always ends in a reset. */
		cause = RESET_GUARD_CAUSE_FAULT;
	} else if (armed != 0u) {
		/* The watchdog was running and nobody announced the reset through
		 * reset_guard_prepare_intentional_reset(): taken as a watchdog reset.
		 * An NRST press or a power dip that SRAM survived lands here too; that
		 * only ever counts towards safe mode (see reset_guard.h). */
		cause = RESET_GUARD_CAUSE_WATCHDOG;
	} else {
		cause = RESET_GUARD_CAUSE_OTHER;
	}
	if ((cause == RESET_GUARD_CAUSE_WATCHDOG) || (cause == RESET_GUARD_CAUSE_FAULT)) {
		if (unhealthy < 0xFFu) {
			unhealthy++;
		}
	} else {
		unhealthy = 0u;
	}

	info->last_reset_cause = cause;
	info->last_fault_reason = reason;
	info->consecutive_unhealthy = unhealthy;
	info->watchdog_running = 0u;
	info->safe_mode = (uint8_t)(unhealthy >= RESET_GUARD_UNHEALTHY_LIMIT);
	info->last_fault_pc = pc;
	info->last_fault_lr = lr;

	if ((info->safe_mode != 0u) && (cause == RESET_GUARD_CAUSE_FAULT)) {
		/* Fault loop: this image cannot stay up, and the bootloader can only be
		 * entered from a running app. Start the next image with a clean slate
		 * so it is not judged by this one's history. */
		reset_guard_record_write(rec, 0u, RESET_GUARD_FAULT_NONE, 0u, 0u);
		return RESET_GUARD_BOOT_BOOTLOADER;
	}

	/* Consume the pending fault so a later clean software reset is not
	 * classified as a fault again, and the armed marker with it: any reset
	 * stops a software-started IWDG, so this boot is unarmed until it says
	 * otherwise. */
	reset_guard_record_write(rec, unhealthy, RESET_GUARD_FAULT_NONE, 0u, 0u);
	return (info->safe_mode != 0u) ? RESET_GUARD_BOOT_SAFE_MODE : RESET_GUARD_BOOT_NORMAL;
}

static void reset_guard_record_fault(volatile reset_guard_record_t *rec,
		uint8_t reason, uint32_t pc, uint32_t lr)
{
	uint8_t unhealthy = 0u;

	if ((reason == RESET_GUARD_FAULT_NONE) || (reason > RESET_GUARD_FAULT_UNKNOWN)) {
		/* Reason 0 would make the next boot read this as a clean software reset. */
		reason = RESET_GUARD_FAULT_UNKNOWN;
	}
	if (reset_guard_record_valid(rec) != 0u) {
		unhealthy = rec->consecutive_unhealthy;
	}
	/* The reason replaces the armed marker: a pending fault outranks it at
	 * boot, and the range check above keeps a caller from forging bit 7. */
	reset_guard_record_write(rec, unhealthy, reason, pc, lr);
}

/* armed is RESET_GUARD_RECORD_ARMED or 0; count and any pending fault stay. */
static void reset_guard_record_set_armed(volatile reset_guard_record_t *rec, uint8_t armed)
{
	uint8_t unhealthy = 0u;
	uint8_t reason = RESET_GUARD_FAULT_NONE;
	uint32_t pc = 0u;
	uint32_t lr = 0u;

	if (reset_guard_record_valid(rec) != 0u) {
		unhealthy = rec->consecutive_unhealthy;
		reason = (uint8_t)(rec->pending_fault_reason & (uint8_t)~RESET_GUARD_RECORD_ARMED);
		pc = rec->fault_pc;
		lr = rec->fault_lr;
	}
	reset_guard_record_write(rec, unhealthy, (uint8_t)(reason | armed), pc, lr);
}

static uint8_t reset_guard_supervisor_step(reset_guard_supervisor_t *sup,
		uint8_t seen_mask, uint8_t hw_settled, uint32_t now)
{
	uint8_t all_seen = (uint8_t)((seen_mask & RESET_GUARD_TASK_ALL) == RESET_GUARD_TASK_ALL);
	uint8_t actions = (all_seen != 0u) ? RESET_GUARD_ACT_CLEAR_MASK : 0u;

	if (sup->phase == RESET_GUARD_PHASE_FIRST_PASS) {
		sup->phase = RESET_GUARD_PHASE_WAIT_ALL;
		sup->phase_start_tick = now;
	}

	if (sup->phase == RESET_GUARD_PHASE_SETTLE) {
		/* Reloading before PR/RLR have crossed clock domains would reload the
		 * reset-value counter. A stuck status flag must not stall the start
		 * forever either, so carry on after the bound. */
		if ((hw_settled == 0u) &&
				((uint32_t)(now - sup->phase_start_tick) < RESET_GUARD_IWDG_SETTLE_MS)) {
			return 0u;
		}
		sup->phase = RESET_GUARD_PHASE_RUN;
		return RESET_GUARD_ACT_FEED;
	}

	if (sup->phase == RESET_GUARD_PHASE_WAIT_ALL) {
		/* The watchdog only starts once every task has left its init path
		 * (two of them sleep 1 s first): from here on check-in rounds are
		 * milliseconds apart, so the 512 ms reset-value timeout that applies
		 * until PR/RLR take effect cannot fire on a healthy system. A task
		 * that never gets there is a hang like any other: after the grace
		 * period the watchdog is armed anyway and left to expire. */
		if ((all_seen == 0u) &&
				((uint32_t)(now - sup->phase_start_tick) < RESET_GUARD_INIT_GRACE_MS)) {
			return 0u;
		}
		sup->last_round_tick = now;
		sup->healthy_since_tick = now;
		if (sup->safe_mode != 0u) {
			sup->phase = RESET_GUARD_PHASE_RUN;
		} else {
			sup->phase = RESET_GUARD_PHASE_SETTLE;
			sup->phase_start_tick = now;
			actions |= RESET_GUARD_ACT_START;
		}
		return actions;
	}

	if (all_seen == 0u) {
		return 0u;
	}

	if ((uint32_t)(now - sup->last_round_tick) > RESET_GUARD_LATE_ROUND_MS) {
		sup->healthy_since_tick = now;
	}
	sup->last_round_tick = now;
	if (sup->safe_mode == 0u) {
		actions |= RESET_GUARD_ACT_FEED;
	}
	if ((sup->healthy_marked == 0u) &&
			((uint32_t)(now - sup->healthy_since_tick) >= RESET_GUARD_HEALTHY_MS)) {
		sup->healthy_marked = 1u;
		actions |= RESET_GUARD_ACT_MARK_HEALTHY;
	}
	return actions;
}

/* ---- glue: registers, retained RAM address, reset ---- */

static void reset_guard_iwdg_start(void)
{
	uint32_t primask;

	/* Marker first, key second: the next boot sees no IWDGRSTF (the bootloader
	 * removes the flags), so a watchdog that runs with the marker clear would
	 * reset the board uncounted, forever. Interrupts off so a fault handler
	 * never reads a half-written record. */
	primask = critical_section_enter();
	reset_guard_record_set_armed(RESET_GUARD_RECORD_PTR, RESET_GUARD_RECORD_ARMED);
	critical_section_exit(primask);

	/* Without the freeze bit a breakpoint longer than the timeout resets the
	 * target under the debugger. */
	DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;
	RESET_GUARD_IWDG_KEY(0xCCCCu);
	RESET_GUARD_IWDG_KEY(0x5555u);
	IWDG->PR = RESET_GUARD_IWDG_PRESCALER;
	IWDG->RLR = RESET_GUARD_IWDG_RELOAD;
	reset_guard_info.watchdog_running = 1u;
}

void reset_guard_boot(void)
{
	uint32_t csr = RCC->CSR;

	/* The flags accumulate until removed; left set, every later boot would
	 * look like the worst reset since power-on. */
	RCC->CSR |= RCC_CSR_RMVF;

	if (reset_guard_boot_apply(RESET_GUARD_RECORD_PTR, csr, &reset_guard_info) ==
			RESET_GUARD_BOOT_BOOTLOADER) {
		Request_Affine_Bootloader_And_Reset();
	}
	/* Safe mode = the watchdog is never started this boot, i.e. exactly the
	 * behaviour before the reset guard existed. */
	reset_guard_supervisor.safe_mode = reset_guard_info.safe_mode;
}

void reset_guard_checkin(uint8_t task_bit)
{
	/* Tasks of different priority share the mask: an unguarded |= preempted by
	 * the supervisor's clear would write stale bits of other tasks back. */
	uint32_t primask = critical_section_enter();

	reset_guard_seen_mask |= task_bit;
	critical_section_exit(primask);
}

void reset_guard_supervise(uint32_t now)
{
	uint8_t hw_settled = (uint8_t)((IWDG->SR & RESET_GUARD_IWDG_SR_BUSY) == 0u);
	uint8_t actions = reset_guard_supervisor_step(&reset_guard_supervisor,
			reset_guard_seen_mask, hw_settled, now);

	if ((actions & RESET_GUARD_ACT_CLEAR_MASK) != 0u) {
		reset_guard_seen_mask = 0u;
	}
	if ((actions & RESET_GUARD_ACT_START) != 0u) {
		reset_guard_iwdg_start();
	}
	if ((actions & RESET_GUARD_ACT_FEED) != 0u) {
		RESET_GUARD_IWDG_KEY(0xAAAAu);
	}
	if ((actions & RESET_GUARD_ACT_MARK_HEALTHY) != 0u) {
		/* Only the count is forgiven. The watchdog keeps running, so the marker
		 * has to stay: dropped here, a hang after the first minute would still
		 * reset the board but read back as cause OTHER, count 0. */
		uint32_t primask = critical_section_enter();

		reset_guard_record_write(RESET_GUARD_RECORD_PTR, 0u,
				(reset_guard_info.watchdog_running != 0u) ?
				RESET_GUARD_RECORD_ARMED : RESET_GUARD_FAULT_NONE, 0u, 0u);
		critical_section_exit(primask);
	}
}

void reset_guard_prepare_intentional_reset(void)
{
	/* Last statement before an intentional NVIC_SystemReset(): without it the
	 * next boot finds the armed marker and counts the reset as a watchdog
	 * reset. Interrupts stay off for good, so no task can run (or hang) between
	 * here and the reset. A reset site that forgets this call is fail-safe: it
	 * is counted as a watchdog reset, which by itself ends in one safe-mode
	 * boot at worst; the bootloader hand-off still needs a real fault record. */
	__disable_irq();
	reset_guard_record_set_armed(RESET_GUARD_RECORD_PTR, 0u);
	__DSB();
}

void reset_guard_fault(uint8_t reason, uint32_t pc, uint32_t lr)
{
	/* Reached from fault handlers, PendSV (stack check) and pre-scheduler init:
	 * no RTOS, no HAL, nothing that can block or fault again. */
	__disable_irq();
	reset_guard_record_fault(RESET_GUARD_RECORD_PTR, reason, pc, lr);
	__DSB();
	NVIC_SystemReset();
}

/* noinline: the return address is the only record of which assert fired. */
__attribute__((noinline)) void reset_guard_assert_failed(void)
{
	reset_guard_fault(RESET_GUARD_FAULT_ASSERT,
			(uint32_t)(uintptr_t)__builtin_return_address(0), 0u);
}

void reset_guard_get_info(reset_guard_info_t *out)
{
	if (out != NULL) {
		*out = reset_guard_info;
	}
}
