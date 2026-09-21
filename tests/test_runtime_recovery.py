"""Execute firmware C with fake peripherals; no target hardware or flashing.

The touch fixture isolates framing/acquisition from the sensor/RTOS tasks. LED
fixtures compile the complete driver/parser modules. FW_TEST_REV can select a
Git revision to verify that these behavioral regressions fail before the fix.
"""
import unittest

from native_harness import NativeBuilder, function, no_includes, source


def touch_module():
    touch = source("Core/Src/capsense_uart.c")
    return no_includes(touch.split("#define CAPSENSE_CONSECUTIVE_FAILURE_RESET_THRESHOLD")[0]) + "\n" + "\n".join(
        function(touch, signature) for signature in (
            "static bool capsense_data_proc(uint8_t *uart_dma_buffer){",
            "static bool capsense_data_proc_legacy(uint8_t *uart_dma_buffer){",
        )
    )


def ws2812_module():
    module = no_includes(source("Core/Src/led_ws2812.c"))
    # The target HAL supplies a weak no-op error callback when the driver
    # does not override it (as on the pre-fix revision).
    if "void HAL_TIM_ErrorCallback(" not in module:
        module += "\nvoid HAL_TIM_ErrorCallback(TIM_HandleTypeDef *h) {}\n"
    return module


def mai2led_module():
    return source("Core/Inc/mai2led.h") + no_includes(source("Core/Src/mai2led.c"))


MODULES = {"touch": touch_module, "ws2812": ws2812_module, "mai2led": mai2led_module}


class RuntimeRecoveryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-runtime-")
        cls.addClassCleanup(cls.builder.cleanup)

    def run_case(self, module, case, hint=0):
        exe = self.builder.build(module + str(hint), module + "_test.c", MODULES[module](),
                                 defines=(f"CAPSENSE_UART_PROTOCOL_HINT={hint}",))
        proc = self.builder.run(exe, case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_legacy_checksum_collision_is_deferred_then_resolved(self):
        self.run_case("touch", 0)

    def test_checksum_zero_prefix_does_not_lock_as_legacy(self):
        self.run_case("touch", 1)

    def test_rolling_checksum_and_fragmentation(self):
        self.run_case("touch", 2)

    def test_locked_checksum_rejects_corruption_without_legacy_fallback(self):
        self.run_case("touch", 3)

    def test_known_checksum_board_accepts_ambiguous_idle(self):
        self.run_case("touch", 4, hint=1)

    def test_known_legacy_board_accepts_ambiguous_idle(self):
        self.run_case("touch", 5, hint=2)

    def test_lost_led_completion_recovers_latest_color(self):
        self.run_case("ws2812", 0)

    def test_led_error_is_recovered_in_task_not_isr(self):
        self.run_case("ws2812", 1)

    def test_led_stop_failure_keeps_buffer_owned(self):
        self.run_case("ws2812", 2)

    def test_led_busy_and_start_failure_recover(self):
        self.run_case("ws2812", 3)

    def test_led_fast_completion_and_tick_wrap(self):
        self.run_case("ws2812", 4)

    def test_uart_led_compatibility_commands(self):
        self.run_case("mai2led", 0)

    def test_uart_led_unknown_and_bad_length_remain_rejected(self):
        self.run_case("mai2led", 1)

    def test_uart_led_fragmented_escaped_color_and_ordered_replies(self):
        self.run_case("mai2led", 2)

    def test_uart_led_resyncs_on_sync_inside_truncated_frame(self):
        self.run_case("mai2led", 3)

    def test_uart_led_protocol_noop_commands_are_acked(self):
        self.run_case("mai2led", 4)

    def test_uart_led_captured_game_frames_are_accepted(self):
        self.run_case("mai2led", 5)
