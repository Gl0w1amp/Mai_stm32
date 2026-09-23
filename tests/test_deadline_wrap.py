"""Signed-deadline wrap regression; no target hardware or flashing.

`(int32_t)(deadline - HAL_GetTick()) > 0` reads true again 2^31 ms (24.86 days)
after any deadline, including a never-armed 0: the benchmark quiet period then
silenced the CDC live stream and the heartbeat hold suppressed key mapping
until the tick wrapped at 49.7 days. The fixture runs the real functions from
benchmark.c / serial_commands.c against a fake tick and fake critical sections.

FW_TEST_REV=<pre-fix revision, e.g. v1.6.2-beta.1> runs the same cases against
the old code (a shim then stands in for benchmark_quiet_arm(), doing what the
old setters did inline): the never-armed and latched-expiry cases must fail.
"""
import re
import unittest

from native_harness import NativeBuilder, function, source


def defines(text, *names):
    return [re.search(r"^#define[ \t]+" + name + r"\b.*$", text, flags=re.MULTILINE).group(0)
            for name in names]


def declarations(text, prefix):
    """File-scope `[static] volatile <type> <prefix>... = <init>;` lines."""
    return re.findall(r"^(?:static[ \t]+)?volatile[ \t]+\w+[ \t]+" + prefix + r"\w*[ \t]*=[^;\n]*;",
                      text, flags=re.MULTILINE)


def deadline_module():
    header = source("Core/Inc/benchmark.h").replace("\r\n", "\n")
    bench = source("Core/Src/benchmark.c").replace("\r\n", "\n")
    cmds = source("Core/Src/serial_commands.c").replace("\r\n", "\n")

    parts = defines(header, "BENCHMARK_REPLY_OVERHEAD", "BENCHMARK_MAX_PAYLOAD")
    parts += defines(cmds, "BENCHMARK_EVENT_PAYLOAD", "BENCHMARK_EVENT_DELAY_MS_DEFAULT",
                     "BENCHMARK_QUIET_PERIOD_MS", "HEART_BEAT_HOLD_MS")
    parts += declarations(bench, "benchmark_quiet_") + declarations(bench, "benchmark_event_")
    parts.append(function(bench, "uint32_t benchmark_read_u32_le(const uint8_t *src)"))
    if "void benchmark_quiet_arm(uint32_t duration_ms)" in bench:
        parts.append(function(bench, "void benchmark_quiet_arm(uint32_t duration_ms)"))
    else:
        parts.append("void benchmark_quiet_arm(uint32_t duration_ms)\n"
                     "{ benchmark_quiet_until_ms = HAL_GetTick() + duration_ms; }")
    parts.append(function(bench, "uint8_t benchmark_quiet_active(void)"))
    parts += declarations(cmds, "heart_beat_")
    parts.append(re.search(r"typedef struct \{[^{}]*\} serial_command_context_t;", cmds).group(0))
    # Both heartbeat holds share one latched-deadline helper pair where the
    # revision has the COM-port hold.
    parts += [function(cmds, signature) for signature in HOLD_HELPERS if signature in cmds]
    parts += [function(cmds, signature) for signature in (
        "void heart_beat_refresh(void)",
        "uint8_t heart_beat_active(void)",
        "static void handle_serial_cmd_benchmark(const serial_command_context_t *ctx)",
        "static void handle_serial_cmd_benchmark_event(const serial_command_context_t *ctx)",
        "static void handle_serial_cmd_benchmark_hid_event(const serial_command_context_t *ctx)",
    )]
    parts += [function(cmds, signature) for signature in CDC_HOLD if signature in cmds]
    return "\n".join(parts)


HOLD_HELPERS = ("static void heart_beat_hold_refresh(volatile uint32_t *deadline_ms,",
                "static uint8_t heart_beat_hold_active(volatile uint32_t *deadline_ms,")
CDC_HOLD = ("static void heart_beat_cdc_refresh(void)", "uint8_t heart_beat_cdc_active(void)")


def deadline_defines():
    cmds = source("Core/Src/serial_commands.c")
    return ("HAVE_HEART_BEAT_CDC",) if all(signature in cmds for signature in CDC_HOLD) else ()


QUIET, HEART_BEAT, HANDLERS, HEART_BEAT_CDC = 0, 10, 20, 30


class DeadlineWrapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-deadline-")
        cls.addClassCleanup(cls.builder.cleanup)

    def run_case(self, case):
        exe = self.builder.build("deadline", "deadline_test.c", deadline_module(),
                                 defines=deadline_defines())
        proc = self.builder.run(exe, case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    # The COM-port heartbeat hold (it alone picks the binary CDC stream) runs
    # the same seven cases as the any-transport hold. Error on revisions that
    # have no such hold.
    def test_com_port_heart_beat_hold_has_the_same_latched_deadline(self):
        for case in range(7):
            with self.subTest(case=case):
                self.run_case(HEART_BEAT_CDC + case)

    def test_quiet_never_armed_stays_inactive_over_whole_tick_range(self):
        self.run_case(QUIET + 0)

    def test_quiet_is_active_until_its_deadline(self):
        self.run_case(QUIET + 1)

    def test_quiet_armed_before_tick_wrap_expires_after_it(self):
        self.run_case(QUIET + 2)

    def test_quiet_expiry_stays_latched_beyond_2_pow_31_ms(self):
        self.run_case(QUIET + 3)

    def test_quiet_rearms_and_extends(self):
        self.run_case(QUIET + 4)

    def test_quiet_tick_reads_are_inside_balanced_critical_sections(self):
        self.run_case(QUIET + 5)

    def test_quiet_arm_racing_expiry_is_not_lost(self):
        self.run_case(QUIET + 6)

    def test_heart_beat_never_refreshed_stays_inactive_over_whole_tick_range(self):
        self.run_case(HEART_BEAT + 0)

    def test_heart_beat_is_active_until_its_deadline(self):
        self.run_case(HEART_BEAT + 1)

    def test_heart_beat_refreshed_before_tick_wrap_expires_after_it(self):
        self.run_case(HEART_BEAT + 2)

    def test_heart_beat_expiry_stays_latched_beyond_2_pow_31_ms(self):
        self.run_case(HEART_BEAT + 3)

    def test_heart_beat_rearms_and_extends(self):
        self.run_case(HEART_BEAT + 4)

    def test_heart_beat_tick_reads_are_inside_balanced_critical_sections(self):
        self.run_case(HEART_BEAT + 5)

    def test_heart_beat_refresh_racing_expiry_is_not_lost(self):
        self.run_case(HEART_BEAT + 6)

    def test_benchmark_command_keeps_its_quiet_duration(self):
        self.run_case(HANDLERS + 0)

    def test_benchmark_event_command_keeps_its_quiet_duration(self):
        self.run_case(HANDLERS + 1)

    def test_benchmark_hid_event_command_keeps_its_quiet_duration(self):
        self.run_case(HANDLERS + 2)

    def test_removed_global_deadline_has_no_other_users(self):
        # The deadline may only move together with its latch, i.e. through
        # benchmark_quiet_arm(); a second writer would reintroduce the defect.
        for path in ("Core/Inc/benchmark.h", "Core/Src/serial_commands.c",
                     "Core/Src/usb_reporter.c", "Core/Src/app_freertos.c"):
            self.assertNotIn("benchmark_quiet_until_ms", source(path), path)


if __name__ == "__main__":
    unittest.main()
