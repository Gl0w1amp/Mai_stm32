"""Re-closure filter of the buttons; no target hardware or flashing.

tests/native/button_reclosure_test.c runs the real button.c against fake GPIO
levels, one scan per 3 ms. The defect: button_scan reported the raw pin, so a key
that closed again 9-21 ms after it opened (22-36 % of the rising edges in the
2026 field traces) reached the host as a second press. CurvaHIDInput up to 0.1.4
and the keyboard HID turn each such edge into a key press, and about a hundred
notes were judged early by one.

FW_TEST_REV=<git rev> runs the same fixture against a committed revision; on a
pre-fix revision exactly the cases marked PRE-FIX FAIL must fail.
"""
import unittest

from native_harness import NativeBuilder, no_includes, source

HEADER = "Core/Inc/button.h"
BUTTON = "Core/Src/button.c"


class ButtonReclosureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-button-reclosure-")
        cls.addClassCleanup(cls.builder.cleanup)

    def run_case(self, case):
        code = source(BUTTON)
        defines = ("HAS_RECLOSURE_STATS=1",) if "button_reclosure_stats_get" in code else ()
        module = no_includes(source(HEADER)) + "\n" + no_includes(code)
        exe = self.builder.build("button_reclosure", "button_reclosure_test.c", module, defines=defines)
        proc = self.builder.run(exe, case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_first_press_and_release_add_no_delay(self):
        self.run_case(0)

    def test_measured_rebound_shapes_are_dropped(self):
        """PRE-FIX FAIL"""
        self.run_case(1)

    def test_rebound_chain_is_dropped(self):
        """PRE-FIX FAIL"""
        self.run_case(2)

    def test_real_re_press_is_reported_after_the_hold(self):
        """PRE-FIX FAIL"""
        self.run_case(3)

    def test_window_and_hold_limits(self):
        """PRE-FIX FAIL"""
        self.run_case(4)

    def test_rebound_leaves_other_keys_alone(self):
        self.run_case(5)

    def test_function_pins_are_filtered_one_by_one(self):
        """PRE-FIX FAIL"""
        self.run_case(6)

    def test_counters(self):
        """PRE-FIX FAIL"""
        self.run_case(7)


if __name__ == "__main__":
    unittest.main()
