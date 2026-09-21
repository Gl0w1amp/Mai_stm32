"""Reset guard: execute the real decision logic on the host; no target hardware.

The native cases compile Core/Src/reset_guard.c complete (logic and register
glue) against fake RCC/IWDG/DBGMCU registers whose bit values are read from the
vendor device header, and replay reset sequences across simulated boots. The
wiring tests check statically that every dead-end (fault handlers,
Error_Handler, configASSERT, RTOS hooks) and every task loop is connected.

The app only runs behind the Affine bootloader, which removes the RCC reset
flags before jumping (HAL_RCC_DeInit -> RMVF). The "real_chain" cases therefore
boot with RCC->CSR == 0 every time and must get FAULT / WATCHDOG from the
retained record alone; the older cases keep covering boots that still carry
flags (debugger start without the bootloader).
FW_TEST_REV can select a Git revision to verify the tests fail before the fix.
"""
import re
import unittest

from native_harness import ROOT, NativeBuilder, function, no_includes, source

DEVICE_HEADER = "Drivers/CMSIS/Device/ST/STM32G4xx/Include/stm32g431xx.h"
REGISTER_BITS = (
    "RCC_CSR_RMVF", "RCC_CSR_OBLRSTF", "RCC_CSR_PINRSTF", "RCC_CSR_BORRSTF",
    "RCC_CSR_SFTRSTF", "RCC_CSR_IWDGRSTF", "RCC_CSR_WWDGRSTF", "RCC_CSR_LPWRRSTF",
    "IWDG_SR_PVU", "IWDG_SR_RVU", "IWDG_SR_WVU", "DBGMCU_APB1FZR1_DBG_IWDG_STOP",
)
TASKS = {
    "Touch_Task": ("RESET_GUARD_TASK_TOUCH", "osDelay("),
    "Button_Task": ("RESET_GUARD_TASK_BUTTON", "osDelay(3)"),
    "Command_Task": ("RESET_GUARD_TASK_COMMAND", "ulTaskNotifyTake("),
    "LED_Task": ("RESET_GUARD_TASK_LED", "if (LED_StateLock()"),
    "UsbTx_Task": ("RESET_GUARD_TASK_USBTX", "usb_reporter_service("),
}


def text(path):
    return source(path).replace("\r\n", "\n")


def device_defines():
    header = text(DEVICE_HEADER)

    def pos(name):
        return int(re.search(rf"#define {name}_Pos\s+\((\d+)U\)", header).group(1))

    defines = [f"{name}={1 << pos(name)}u" for name in REGISTER_BITS]
    defines.append(f"IWDG_PR_PR_2={4 << pos('IWDG_PR_PR')}u")
    return tuple(defines)


def reset_guard_module():
    return text("Core/Inc/reset_guard.h") + no_includes(text("Core/Src/reset_guard.c"))


def body(path, signature):
    return function(text(path), signature + "\n{")


class ResetGuardNativeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-reset-guard-")
        cls.addClassCleanup(cls.builder.cleanup)

    def run_case(self, case):
        exe = self.builder.build("reset_guard", "reset_guard_test.c", reset_guard_module(),
                                 defines=device_defines())
        proc = self.builder.run(exe, case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_garbage_record_is_treated_as_empty(self):
        self.run_case(0)

    def test_power_on_clears_count_and_reset_flags_are_removed(self):
        self.run_case(1)

    def test_third_watchdog_boot_is_safe_mode_without_bootloader(self):
        self.run_case(2)

    def test_third_fault_boot_requests_bootloader_and_clears_record(self):
        self.run_case(3)

    def test_healthy_mark_clears_count_after_sixty_seconds(self):
        self.run_case(4)

    def test_clean_software_reset_between_watchdog_resets_clears_count(self):
        self.run_case(5)

    def test_fault_record_round_trips_and_is_consumed_once(self):
        self.run_case(6)

    def test_watchdog_start_sequence_and_feed_needs_every_task(self):
        self.run_case(7)

    def test_missed_window_restarts_healthy_timer(self):
        self.run_case(8)

    def test_stuck_status_flags_are_bounded_across_tick_wrap(self):
        self.run_case(9)

    def test_classification_precedence_saturation_and_mixed_causes(self):
        self.run_case(10)

    def test_task_that_never_checks_in_is_left_to_the_watchdog_after_grace(self):
        self.run_case(11)

    def test_real_chain_third_fault_boot_requests_bootloader_with_clean_record(self):
        self.run_case(12)

    def test_real_chain_third_hung_task_boot_is_safe_mode_without_bootloader(self):
        self.run_case(13)

    def test_real_chain_announced_resets_while_armed_are_never_counted(self):
        self.run_case(14)

    def test_real_chain_hang_after_the_healthy_mark_is_still_a_watchdog_reset(self):
        self.run_case(15)

    def test_real_chain_fault_while_armed_and_marker_never_leaks_into_reason(self):
        self.run_case(16)

    def test_each_iwdg_status_flag_alone_delays_the_first_reload(self):
        self.run_case(17)


class ResetGuardWiringTests(unittest.TestCase):
    def test_retained_record_is_outside_linker_ram_and_clear_of_the_marker(self):
        linker = text("STM32G431CBUX_BOOTLOADER_APP.ld")
        ram = re.search(r"RAM\s+\(xrw\)\s*:\s*ORIGIN\s*=\s*(0x[0-9A-Fa-f]+),\s*LENGTH\s*=\s*(0x[0-9A-Fa-f]+)", linker)
        ram_end = int(ram.group(1), 16) + int(ram.group(2), 16)
        record = int(re.search(r"reset_guard_record_t \*\)(0x[0-9A-Fa-f]+)UL", text("Core/Src/reset_guard.c")).group(1), 16)
        marker = re.search(r"AFFINE_BOOT_REQUEST_ADDRESS\s+\((0x[0-9A-Fa-f]+) \+ (0x[0-9A-Fa-f]+)\)", text("Core/Src/dfu_jump.c"))
        marker = int(marker.group(1), 16) + int(marker.group(2), 16)
        self.assertGreaterEqual(record, ram_end)
        self.assertLessEqual(record + 16, 0x20008000)
        self.assertEqual(record % 4, 0)
        self.assertTrue(record >= marker + 4 or record + 16 <= marker)
        # STM32G431CBUX_FLASH.ld maps all 32K as RAM: linked with it, the record
        # would sit inside the main stack and never survive to the next boot.
        workflow = text(".github/workflows/build-stm32.yml")
        self.assertEqual(set(re.findall(r"-T(\S+\.ld)", workflow)), {"../STM32G431CBUX_BOOTLOADER_APP.ld"})

    def test_reserved_ram_is_documented_with_both_tenants(self):
        for path in ("STM32G431CBUX_BOOTLOADER_APP.ld", "Core/Src/dfu_jump.c"):
            for address in ("0x20007F00", "0x20007F10"):
                self.assertIn(address, text(path), path)

    def test_every_intentional_reset_announces_itself_to_the_reset_guard(self):
        # The bootloader removes the reset flags, so a reset that leaves the
        # armed marker behind is counted as a watchdog reset on the next boot.
        hook = "reset_guard_prepare_intentional_reset();"
        expected = {"Core/Src/dfu_jump.c": 2, "Core/Src/serial_commands.c": 2}
        for path, count in expected.items():
            lines = [line.strip() for line in text(path).splitlines() if line.strip()]
            resets = [i for i, line in enumerate(lines) if line == "NVIC_SystemReset();"]
            self.assertEqual(len(resets), count, path)
            for index in resets:
                self.assertEqual(lines[index - 1], hook, f"{path}: {lines[index - 3:index + 1]}")
            self.assertEqual(text(path).count(hook), count, path)
        for name in ("Request_DFU_Mode_And_Reset", "Request_Affine_Bootloader_And_Reset"):
            self.assertIn(hook, body("Core/Src/dfu_jump.c", f"void {name}(void)"))
        # Any other reset site has to be added above (or be a fault path).
        for path in sorted((ROOT / "Core" / "Src").glob("*.c")):
            relative = path.relative_to(ROOT).as_posix()
            if relative not in expected:
                allowed = 1 if relative == "Core/Src/reset_guard.c" else 0
                self.assertEqual(len(re.findall(r"\bNVIC_SystemReset\s*\(\s*\)\s*;", text(relative))), allowed, relative)
        self.assertIn("NVIC_SystemReset();", body("Core/Src/reset_guard.c", "void reset_guard_fault(uint8_t reason, uint32_t pc, uint32_t lr)"))
        self.assertIn("void reset_guard_prepare_intentional_reset(void);", text("Core/Inc/reset_guard.h"))
        prepare = body("Core/Src/reset_guard.c", "void reset_guard_prepare_intentional_reset(void)")
        self.assertLess(prepare.index("__disable_irq();"), prepare.index("reset_guard_record_set_armed(RESET_GUARD_RECORD_PTR, 0u);"))
        self.assertLess(prepare.index("reset_guard_record_set_armed("), prepare.index("__DSB();"))
        # Interrupts stay off until the reset: no task may run in between.
        for forbidden in ("__enable_irq", "critical_section_exit", "__set_PRIMASK", "osDelay"):
            self.assertNotIn(forbidden, prepare)

    def test_record_updates_in_task_context_are_atomic_and_marker_precedes_start(self):
        start = body("Core/Src/reset_guard.c", "static void reset_guard_iwdg_start(void)")
        order = [start.index(token) for token in (
            "critical_section_enter();",
            "reset_guard_record_set_armed(RESET_GUARD_RECORD_PTR, RESET_GUARD_RECORD_ARMED);",
            "critical_section_exit(primask);",
            "RESET_GUARD_IWDG_KEY(0xCCCCu);")]
        self.assertEqual(order, sorted(order))
        supervise = body("Core/Src/reset_guard.c", "void reset_guard_supervise(uint32_t now)")
        healthy = supervise[supervise.index("RESET_GUARD_ACT_MARK_HEALTHY"):]
        order = [healthy.index(token) for token in (
            "critical_section_enter();", "reset_guard_record_write(RESET_GUARD_RECORD_PTR", "critical_section_exit(primask);")]
        self.assertEqual(order, sorted(order))
        self.assertIn("RESET_GUARD_RECORD_ARMED", healthy)

    def test_boot_classification_runs_right_after_the_dfu_check(self):
        main = body("Core/Src/main.c", "int main(void)")
        self.assertLess(main.index("Enhanced_Jump_To_DFU_Mode();"), main.index("reset_guard_boot();"))
        self.assertLess(main.index("reset_guard_boot();"), main.index("HAL_Init();"))

    def test_error_handler_resets_instead_of_spinning(self):
        handler = body("Core/Src/main.c", "void Error_Handler(void)")
        self.assertIn("reset_guard_fault(RESET_GUARD_FAULT_ERROR_HANDLER", handler)
        self.assertNotIn("while", handler)

    def test_fault_handlers_capture_the_stacked_frame_and_reset(self):
        it = text("Core/Src/stm32g4xx_it.c")
        shim = it[it.index("#define RESET_GUARD_EXCEPTION_SHIM"):it.index("void reset_guard_exception(const uint32_t *frame, uint32_t exc_return, uint32_t reason)\n{")]
        for line in ('"tst lr, #4\\n"', '"mrseq r0, msp\\n"', '"mrsne r0, psp\\n"', '"mov r1, lr\\n"', '"b reset_guard_exception\\n"'):
            self.assertIn(line, shim)
        for handler, literal, reason in (("HardFault", "1", "HARDFAULT"), ("MemManage", "2", "MEMMANAGE"),
                                         ("BusFault", "3", "BUSFAULT"), ("UsageFault", "4", "USAGEFAULT")):
            self.assertIn(f"void {handler}_Handler(void) __attribute__((naked));", it)
            self.assertIn(f'RESET_GUARD_EXCEPTION_SHIM("{literal}");', body("Core/Src/stm32g4xx_it.c", f"void {handler}_Handler(void)"))
            self.assertRegex(text("Core/Inc/reset_guard.h"), rf"#define RESET_GUARD_FAULT_{reason}\s+{literal}u")
        self.assertIn("reset_guard_fault(RESET_GUARD_FAULT_NMI", body("Core/Src/stm32g4xx_it.c", "void NMI_Handler(void)"))
        exception = function(it, "void reset_guard_exception(const uint32_t *frame, uint32_t exc_return, uint32_t reason)\n{")
        self.assertIn("SRAM_BASE", exception)
        self.assertIn("frame[5]", exception)
        self.assertIn("frame[6]", exception)
        self.assertIn("reset_guard_fault(", exception)

    def test_rtos_dead_ends_route_to_the_reset_guard(self):
        config = text("Core/Inc/FreeRTOSConfig.h")
        self.assertRegex(config, r"#define configCHECK_FOR_STACK_OVERFLOW\s+2\n")
        self.assertRegex(config, r"#define configUSE_MALLOC_FAILED_HOOK\s+1\n")
        asserts = [line for line in config.split("\n") if line.startswith("#define configASSERT")]
        self.assertEqual(len(asserts), 1)
        self.assertIn("reset_guard_assert_failed();", asserts[0])
        self.assertNotIn("for", asserts[0])
        prototype = config.index("void reset_guard_assert_failed(void)")
        guard = config.rindex("#if", 0, prototype)
        self.assertIn("__GNUC__", config[guard:prototype])
        self.assertIn("__ASSEMBLER__", config[guard:prototype])
        self.assertLess(prototype, config.index("#endif", guard))
        # The kernel in this tree must actually consume these names.
        self.assertIn("taskCHECK_FOR_STACK_OVERFLOW();", text("Middlewares/Third_Party/FreeRTOS/Source/tasks.c"))
        self.assertIn("configCHECK_FOR_STACK_OVERFLOW > 1", text("Middlewares/Third_Party/FreeRTOS/Source/include/stack_macros.h"))
        self.assertIn("vApplicationMallocFailedHook();", text("Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c"))
        app = "Core/Src/app_freertos.c"
        self.assertIn("reset_guard_fault(RESET_GUARD_FAULT_STACK_OVERFLOW",
                      body(app, "void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)"))
        self.assertIn("reset_guard_fault(RESET_GUARD_FAULT_MALLOC_FAILED",
                      body(app, "void vApplicationMallocFailedHook(void)"))

    def test_every_task_loop_checks_in_before_it_can_block(self):
        app = text("Core/Src/app_freertos.c")
        for task, (bit, first_blocking_call) in TASKS.items():
            task_body = body("Core/Src/app_freertos.c", f"void {task}(void const * argument)")
            loop = min(index for index in (task_body.find("while(1)"), task_body.find("for(;;)")) if index >= 0)
            checkin = task_body.index(f"reset_guard_checkin({bit});")
            self.assertLess(loop, checkin, task)
            self.assertLess(checkin, task_body.index(first_blocking_call, loop), task)
            self.assertEqual(app.count(f"reset_guard_checkin({bit});"), 1, task)
        self.assertEqual(app.count("reset_guard_checkin("), len(TASKS))
        self.assertEqual(app.count("reset_guard_supervise("), 1)
        self.assertIn("reset_guard_supervise(HAL_GetTick());",
                      body("Core/Src/app_freertos.c", "void UsbTx_Task(void const * argument)"))


if __name__ == "__main__":
    unittest.main()
