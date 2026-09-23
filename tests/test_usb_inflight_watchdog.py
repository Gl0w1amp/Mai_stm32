"""USB IN in-flight watchdogs: run the real usb_reporter.c against a fake USB device.

No target hardware or flashing. tests/native/usb_inflight_test.c compiles the
complete reporter and drives it through its public API; DataIn completions are
fired through the reporter's real completion handlers, including from the
critical_section_exit() stub, i.e. at the first instant the masked USB
interrupt could run on the target.

FW_TEST_REV=<git rev> runs the same fixture against a committed revision. On the
pre-fix source the tick-0 case fails behaviourally. The two completion-race
cases cannot fail behaviourally there: the old race window sat between two
volatile loads inside one expression, which offers no hook, so they fail only
because there is no masked snapshot to inject at. The source tests below cover
that defect instead.

The CDC "orphan class-BUSY" cases (class TxState BUSY while the reporter owns no
transfer) pin a path whose behaviour the rewrite had to keep: they are expected
to pass on the pre-rewrite revision as well.
"""
import re
import unittest

from native_harness import NativeBuilder, function, no_includes, source

REPORTER = "Core/Src/usb_reporter.c"
HEADER = "Core/Inc/usb_reporter.h"

HID_SERVICE_FUNCTIONS = (
    "static void usb_reporter_custom_service_endpoint(void)",
    "static void usb_reporter_vendor_service_endpoint(void)",
    "static void usb_reporter_keyboard_service(uint8_t heartbeat_active)",
    "static uint8_t usb_reporter_touch_try_send_part(void)",
    "static void usb_reporter_touch_service(void)",
)


def reporter_module():
    # input_snapshot.h and byte_pack.h only need <stdint.h>, so the real types
    # and packers are used; everything else is faked by the fixture.
    return "\n".join(no_includes(source(path)) for path in (
        "Core/Inc/input_snapshot.h", "Core/Inc/byte_pack.h", HEADER, REPORTER))


def feature_defines():
    reporter = source(REPORTER)
    defines = []
    if "usb_reporter_watchdog_stats_get(" in reporter:
        defines.append("USB_TEST_HAVE_WATCHDOG_STATS")
    if "static uint8_t usb_in_flight_expired(" in reporter:
        defines.append("USB_TEST_HAVE_EXPIRED_HELPER")
    if "static volatile uint8_t cdc_in_watchdog_armed" in reporter:
        defines.append("USB_TEST_HAVE_CDC_ARMED_FLAG")
    if "uint8_t cdc_heartbeat_active" in source(HEADER):
        defines.append("USB_TEST_HAVE_CDC_HEARTBEAT_ARG")
    return tuple(defines)


def reads_of(name, body):
    """Occurrences of `name` that are loads, not the target of a plain store."""
    return len(re.findall(re.escape(name) + r"\b(?!\s*=[^=])", body))


class UsbInFlightWatchdogTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-usb-inflight-")
        cls.addClassCleanup(cls.builder.cleanup)

    def run_case(self, case):
        exe = self.builder.build("usb_inflight", "usb_inflight_test.c",
                                 reporter_module(), defines=feature_defines())
        proc = self.builder.run(exe, case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_expiry_helper_truth_table(self):
        self.run_case(0)

    def test_completion_right_after_snapshot_of_fresh_transfer_is_not_aborted(self):
        self.run_case(1)

    def test_stranded_transfer_is_aborted_exactly_once_and_counted(self):
        self.run_case(2)

    def test_busy_abort_keeps_watchdog_armed_and_retries(self):
        self.run_case(3)

    def test_stranded_transfer_times_out_across_tick_wrap(self):
        self.run_case(4)

    def test_transfer_submitted_at_tick_zero_times_out(self):
        self.run_case(5)

    def test_completion_racing_the_abort_of_an_expired_transfer_is_harmless(self):
        self.run_case(6)

    def test_idle_gates_never_trip_the_watchdog(self):
        self.run_case(7)

    def test_fast_completion_does_not_strand_the_gate(self):
        self.run_case(8)

    def test_cdc_orphan_class_busy_is_timed_from_first_sight_and_aborted_once(self):
        self.run_case(9)

    def test_cdc_orphan_class_busy_times_out_across_tick_wrap_and_from_tick_zero(self):
        self.run_case(10)

    def test_cdc_completion_racing_an_observed_busy_leaves_no_stale_watchdog(self):
        self.run_case(11)


class UsbInFlightWatchdogSourceTests(unittest.TestCase):
    """The original defect (two loads of ISR-written state in one decision) has
    no behavioural hook on a host, so pin it at source level."""

    @classmethod
    def setUpClass(cls):
        cls.reporter = source(REPORTER)
        cls.header = source(HEADER)

    def test_watchdog_stats_api_is_exposed(self):
        for field in ("cdc_abort_count", "custom_abort_count", "vendor_abort_count",
                      "keyboard_abort_count", "touch_abort_count"):
            self.assertRegex(self.header, r"uint32_t\s+[^;{}]*\b" + field + r"\b")
        self.assertIn("} usb_reporter_watchdog_stats_t;", self.header)
        prototype = "void usb_reporter_watchdog_stats_get(usb_reporter_watchdog_stats_t *out)"
        self.assertIn(prototype + ";", self.header)
        self.assertIn(prototype + "\n{", self.reporter)

    def test_hid_service_paths_decide_through_the_snapshot_helper(self):
        gate_timing = r"(\.|->)(armed|start_tick)\b|_in_flight_start_tick\b"
        for signature in HID_SERVICE_FUNCTIONS:
            body = function(self.reporter, signature)
            self.assertNotRegex(body, gate_timing, signature)
        for signature in HID_SERVICE_FUNCTIONS[:3] + HID_SERVICE_FUNCTIONS[4:]:
            body = function(self.reporter, signature)
            self.assertEqual(body.count("usb_in_gate_watchdog_expired("), 1, signature)

    def test_gate_snapshot_is_one_load_per_field_under_mask(self):
        body = function(self.reporter, "static uint8_t usb_in_gate_watchdog_expired(")
        enter = body.index("critical_section_enter()")
        leave = body.index("critical_section_exit(")
        for field in ("gate->ready", "gate->armed", "gate->start_tick"):
            self.assertEqual(reads_of(field, body), 1, field)
            self.assertTrue(enter < body.index(field) < leave, field)

    def test_cdc_watchdog_state_is_loaded_once_under_mask(self):
        body = function(self.reporter, "static uint8_t usb_reporter_cdc_transport_ready(")
        enter = body.index("critical_section_enter()")
        leave = body.index("critical_section_exit(")
        for name in ("cdc_in_ready", "cdc_in_watchdog_armed", "cdc_in_flight_start_tick"):
            self.assertEqual(reads_of(name, body), 1, name)
            load = re.search(r"=\s*" + name + r";", body)
            self.assertIsNotNone(load, name)
            self.assertTrue(enter < load.start() < leave, name)
        recover = function(self.reporter, "static uint8_t usb_reporter_cdc_recover_in_stall(")
        self.assertEqual(reads_of("cdc_in_flight_start_tick", recover), 0)

    def test_every_idle_transition_also_disarms_the_watchdog(self):
        # HID: usb_in_gate_set_idle() is the only place that raises ready.
        self.assertEqual(len(re.findall(r"->ready = 1u;", self.reporter)), 1)
        self.assertNotRegex(self.reporter, r"_gate\.ready\s*=[^=]")
        idle = function(self.reporter, "static void usb_in_gate_set_idle(")
        self.assertIn("gate->armed = 0u;", idle)
        # CDC keeps its discrete variables: every ready=1 store is paired.
        stores = [m.end() for m in re.finditer(r"(?<!uint8_t )cdc_in_ready = 1u;", self.reporter)]
        self.assertGreaterEqual(len(stores), 5)
        for end in stores:
            self.assertIn("cdc_in_watchdog_armed = 0u;", self.reporter[end:end + 80])


if __name__ == "__main__":
    unittest.main()
