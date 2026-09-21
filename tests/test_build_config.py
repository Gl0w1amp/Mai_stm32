"""Build-input consistency checks; no compiler or target hardware needed.

newlib-nano formats %f/%e/%g only when the image is linked with
`-u _printf_float`. That option costs about 12.7 KB of flash (it also drags in
dtoa, assert, fiprintf and abort), so the firmware is linked without it. Without
it a float conversion does not fail to build: it silently prints nothing.
"""
import re
import unittest

from native_harness import ROOT, source

WORKFLOW = ".github/workflows/build-stm32.yml"
CPROJECT = ".cproject"
# First-party code plus the USB middleware this project configures and builds.
SCANNED = ("Core", "Composite", "Middlewares/Third_Party/AL94_USB_Composite")
PRINTF_CALL = re.compile(r"\b(?:v?f?i?printf|v?sn?i?printf)\s*\(")
FLOAT_CONVERSION = re.compile(r'"[^"\n]*%[-+ #0-9.*]*[lL]?[fFeEgGaA][^"\n]*"')


def float_printf_enabled_in_ci():
    return "-u _printf_float" in source(WORKFLOW)


def float_printf_enabled_in_ide():
    match = re.search(r'option\.nanoprintffloat"[^>]*\bvalue="(true|false)"', source(CPROJECT))
    if match is None:
        raise AssertionError("nanoprintffloat option not found in .cproject")
    return match.group(1) == "true"


class BuildConfigTests(unittest.TestCase):
    def test_ci_and_ide_agree_on_float_printf(self):
        # CI links from a hand-written Makefile, local builds from .cproject:
        # a mismatch means the bench binary and the shipped one format differently.
        self.assertEqual(float_printf_enabled_in_ci(), float_printf_enabled_in_ide())

    def test_no_float_conversion_is_printed_without_float_support(self):
        if float_printf_enabled_in_ci() and float_printf_enabled_in_ide():
            self.skipTest("float printf support is linked in")
        offenders = []
        for top in SCANNED:
            for path in sorted((ROOT / top).rglob("*.[ch]")):
                for number, line in enumerate(path.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
                    if PRINTF_CALL.search(line) and FLOAT_CONVERSION.search(line):
                        offenders.append(f"{path.relative_to(ROOT).as_posix()}:{number}: {line.strip()}")
        self.assertEqual(offenders, [], "float conversions print nothing without -u _printf_float; "
                                        "format as integers or re-enable the option in BOTH build inputs")


if __name__ == "__main__":
    unittest.main()
