"""LED host-control timeout vs. LED_CONFIG: run the real led_state.c on the host.

No target hardware or flashing. tests/native/led_state_test.c compiles the
complete module and drives it through its public API with a controllable HAL
tick, holding the LED state lock the way the firmware's callers do.

Defect: LED_ConfigSet() stored a new host timeout without re-arming the host
deadline. Enabling the timeout (0 -> N) while host-controlled left the deadline
at 0: host control was dropped at once below 2^31 ms of uptime and never timed
out above it, until the next host LED frame; a change between two non-zero
timeouts kept the old deadline.

FW_TEST_REV=<pre-fix revision, e.g. v1.6.2-beta.1> runs the same fixture against
the old code: the enable, re-enable, change and status cases must fail there;
the disable-only, host-frame and rejected-config cases pin unchanged behaviour
and pass on both.
"""
import re
import unittest

from native_harness import NativeBuilder, function, no_includes, source, source_files

LED_STATE = "Core/Src/led_state.c"
COMMANDS = "Core/Src/serial_commands.c"


def led_state_module():
    # led_types.h and input_snapshot.h only need <stdint.h>; led_ws2812.h (which
    # pulls in the HAL) is replaced by the fixture's LED_set()/LED_refresh().
    return "\n".join(no_includes(source(path)) for path in (
        "Core/Inc/led_types.h", "Core/Inc/input_snapshot.h", "Core/Inc/led_state.h", LED_STATE))


class LedHostTimeoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-led-state-")
        cls.addClassCleanup(cls.builder.cleanup)

    def run_case(self, case):
        exe = self.builder.build("led_state", "led_state_test.c", led_state_module())
        proc = self.builder.run(exe, case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_timeout_enabled_under_host_control_runs_from_the_change(self):
        self.run_case(0)

    def test_timeout_enabled_beyond_2_pow_31_ms_uptime_still_times_out(self):
        self.run_case(1)

    def test_timeout_enabled_across_tick_wrap_deadline_zero_and_tick_zero(self):
        self.run_case(2)

    def test_timeout_disabled_under_host_control_then_enabled_again(self):
        self.run_case(3)

    def test_timeout_changed_under_host_control_drops_the_old_deadline(self):
        self.run_case(4)

    def test_host_frame_still_rearms_the_deadline(self):
        self.run_case(5)

    def test_rejected_or_local_config_arms_nothing(self):
        self.run_case(6)

    def test_config_reply_reports_the_rearmed_remaining_time(self):
        self.run_case(7)


class LedHostTimeoutLockingTests(unittest.TestCase):
    """LED_ConfigSet() now writes the host deadline, which the LED task reads
    in LED_ServiceStateMachine(): that is only safe under the LED state lock."""

    def test_the_only_config_caller_holds_the_led_state_lock(self):
        # Every first-party source, so a caller added anywhere else shows up.
        callers = [path for path in source_files("Core/Src")
                   if path != LED_STATE and "LED_ConfigSet(" in source(path)]
        self.assertEqual(callers, [COMMANDS])
        commands = source(COMMANDS)
        self.assertEqual(commands.count("LED_ConfigSet("), 1)
        body = function(commands, "static void handle_serial_cmd_led_config(")
        lock = body.index("if (LED_StateLock() != 0u) {")
        call = body.index("LED_ConfigSet(")
        unlock = body.index("LED_StateUnlock();")
        self.assertTrue(lock < call < unlock)

    def test_the_led_task_services_the_state_machine_under_the_same_lock(self):
        text = source("Core/Src/app_freertos.c").replace("\r\n", "\n")
        # The definition, not the prototype further up.
        body = function(text, "void LED_Task(void const * argument)\n{")
        loop = body[body.index("while(1)"):]
        lock = loop.index("if (LED_StateLock() != 0u) {")
        serve = loop.index("LED_ServiceStateMachine(")
        unlock = loop.index("LED_StateUnlock();")
        self.assertTrue(lock < serve < unlock)

    def test_config_rearms_only_inside_the_host_controlled_branch(self):
        body = function(source(LED_STATE), "uint8_t LED_ConfigSet(")
        store = body.index("led_host_timeout_ms = host_timeout_ms;")
        guard = re.search(r"if \(led_mode == LED_MODE_HOST_CONTROLLED\) \{", body)
        self.assertIsNotNone(guard)
        self.assertLess(store, guard.start())
        self.assertEqual(len(re.findall(r"led_host_deadline_ms\s*=[^=]", body)), 1)
        self.assertLess(guard.end(), body.index("led_host_deadline_ms"))


if __name__ == "__main__":
    unittest.main()
