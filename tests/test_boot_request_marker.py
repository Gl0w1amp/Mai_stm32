"""Stale Affine bootloader request: the app clears it at boot; no target hardware.

The Affine bootloader reads and clears the request word at 0x20007F00
(0x424F4F54, "BOOT") only when no host talks to it during its 1 s auto-boot
window. A flash whose first frame lands inside that window ends with BOOT_APP,
a jump without a reset, and left the word set; the next software reset (a
1P/2P switch, RESET, a watchdog) then stayed in the bootloader. Reproduced on
the bench: 0x25, HELLO inside the window, BOOT_APP, then SET_CONTROLLER_ROLE
stayed in the bootloader until a REBOOT.

The native cases run the real Check_DFU_Request() and
Clear_Stale_Affine_Bootloader_Request() with the fixed address redirected to a
host variable. The wiring tests check main()'s order: DFU check first (it needs
nothing to have run), then the clear, then reset_guard_boot(), whose fault-loop
hand-off sets the request on purpose.
FW_TEST_REV=v1.7.0-beta.1 fails every case: the clear does not exist there.
"""
import re
import unittest

from native_harness import NativeBuilder, function, no_includes, source

FIXED_ADDRESS = "(0x20000000 + 0x7F00)"


def text(path):
    return source(path).replace("\r\n", "\n")


def module():
    dfu = no_includes(text("Core/Src/dfu_jump.c"))
    if dfu.count(FIXED_ADDRESS) != 2:
        raise AssertionError("dfu_jump.c no longer defines both request addresses as "
                             + FIXED_ADDRESS)
    dfu = dfu.replace(FIXED_ADDRESS, "((uintptr_t)&fake_ram_word)")
    defines = "\n".join(line for line in dfu.splitlines() if line.startswith("#define "))
    return "\n".join((
        defines,
        function(dfu, "uint8_t Check_DFU_Request(void)"),
        function(dfu, "void Clear_Stale_Affine_Bootloader_Request(void)"),
    ))


def user_code_1():
    main = text("Core/Src/main.c")
    start = main.index("/* USER CODE BEGIN 1 */")
    return main[start:main.index("/* USER CODE END 1 */", start)]


class BootRequestMarkerNativeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-boot-marker-")
        cls.addClassCleanup(cls.builder.cleanup)

    def boot(self, case):
        exe = self.builder.build("boot_request_marker", "boot_request_marker_test.c", module())
        proc = self.builder.run(exe, case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        return proc.stdout.strip()

    def test_stale_affine_request_is_cleared_at_boot(self):
        self.assertEqual(self.boot(1), "dfu=0 word=00000000")

    def test_dfu_request_still_goes_to_dfu_and_is_consumed_there(self):
        self.assertEqual(self.boot(2), "dfu=1 word=00000000")

    def test_other_values_are_left_alone(self):
        self.assertEqual(self.boot(3), "dfu=0 word=12345678")
        self.assertEqual(self.boot(4), "dfu=0 word=00000000")


class BootRequestMarkerWiringTests(unittest.TestCase):
    def test_main_clears_between_the_dfu_check_and_the_reset_guard(self):
        code = user_code_1()
        dfu = code.index("Check_DFU_Request()")
        clear = code.index("Clear_Stale_Affine_Bootloader_Request();")
        guard = code.index("reset_guard_boot();")
        self.assertLess(dfu, clear)
        self.assertLess(clear, guard)

    def test_only_the_request_and_the_clear_touch_the_affine_word(self):
        dfu = text("Core/Src/dfu_jump.c")
        writes = re.findall(r"\*\(volatile uint32_t\*\)AFFINE_BOOT_REQUEST_ADDRESS\s*=\s*(\w+)", dfu)
        self.assertEqual(sorted(writes), ["0", "AFFINE_BOOT_REQUEST_SIGNATURE"])


if __name__ == "__main__":
    unittest.main()
