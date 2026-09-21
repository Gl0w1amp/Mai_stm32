"""Execute firmware C with fake peripherals; no target hardware or flashing.

The touch fixture isolates framing/acquisition from the sensor/RTOS tasks. LED
fixtures compile the complete driver/parser modules. FW_TEST_REV can select a
Git revision to verify that these behavioral regressions fail before the fix.
"""
import os
import re
import unittest

from native_harness import NativeBuilder, function, no_includes, source


def touch_module():
    touch = source("Core/Src/capsense_uart.c")
    return no_includes(touch.split("#define CAPSENSE_CONSECUTIVE_FAILURE_RESET_THRESHOLD")[0]) + "\n" + "\n".join(
        function(touch, signature) for signature in (
            "static bool capsense_data_proc(uint8_t *uart_dma_buffer){",
            "static bool capsense_data_proc_legacy(uint8_t *uart_dma_buffer){",
            # The task-side hand-over lives after the split marker.
            "uint8_t capsense_take_latest_snapshot(void)",
        )
    )


def touch_defines():
    """Test the tie-break threshold the firmware is built with, not a copy."""
    name = "CAPSENSE_AMBIGUOUS_CHECKSUM_LOCK_FRAMES"
    match = re.search(rf"^#define\s+{name}\s+(\w+)\s*$", source("Core/Inc/capsense_internal.h"), re.MULTILINE)
    if match:
        return (f"{name}={match.group(1)}",)
    if os.environ.get("FW_TEST_REV"):
        return ()  # revision predates the constant: the fixture falls back
    raise RuntimeError(f"{name} not found in Core/Inc/capsense_internal.h")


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
DEFINES = {"touch": touch_defines}


class RuntimeRecoveryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-runtime-")
        cls.addClassCleanup(cls.builder.cleanup)

    def run_case(self, module, case, hint=0):
        exe = self.builder.build(module + str(hint), module + "_test.c", MODULES[module](),
                                 defines=(f"CAPSENSE_UART_PROTOCOL_HINT={hint}",) + DEFINES.get(module, tuple)())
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

    def test_changing_ambiguous_checksum_frames_lock_checksum(self):
        self.run_case("touch", 6)

    def test_static_ambiguous_frames_never_lock(self):
        self.run_case("touch", 7)

    def test_ambiguous_frames_are_counted(self):
        self.run_case("touch", 8)

    def test_two_state_carry_stream_never_locks_checksum(self):
        self.run_case("touch", 9)

    def test_undecided_frames_never_reach_the_task(self):
        self.run_case("touch", 10)

    def test_first_snapshot_is_delivered_at_lock(self):
        self.run_case("touch", 11)

    def test_known_checksum_board_publishes_first_frame(self):
        self.run_case("touch", 12, hint=1)

    def test_known_legacy_board_publishes_first_frame(self):
        self.run_case("touch", 12, hint=2)

    def test_zero_sum_legacy_stream_locks_legacy_not_rolling_checksum(self):
        self.run_case("touch", 13)

    def test_two_content_rolling_stream_never_locks_checksum(self):
        self.run_case("touch", 14)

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

    def test_led_recovery_is_counted(self):
        self.run_case("ws2812", 5)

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
