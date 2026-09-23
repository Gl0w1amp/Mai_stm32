"""Keyboard HID key map per controller role: a 2P board must press 2P keys,
and the Select pins must press segatools' Select keys.

No target hardware or flashing. tests/native/keyboard_keymap_test.c runs the
complete usb_reporter.c against a fake USB device that records every report
submitted to the keyboard endpoint, with the role supplied by a fake
USBD_GetControllerRole() (the role that picked PID 52A5/52A6).

The defects: the keyboard HID - the only button path in direct mode, where the
game runs segatools' built-in mai2io/aimeio and no IO DLL - had one fixed map,
segatools' 1P default W E D C X Z A Q. A board set to 2P (SET_CONTROLLER_ROLE,
PID 52A6) still pressed those keys, so both boards played 1P. segatools' 2P
default is numpad 8 9 6 3 2 1 4 7 (games/mai2io/config.c). And the Select pins
PB10/PB11 (button_bits[1] bits 4/5) pressed F5/F6, which nothing in segatools
reads, so direct mode had no Select. The pin names the input, not the board:
PB10 is player 1's SELECT (p1Btn9 '3'), PB11 player 2's (p2Btn9 keypad '*'),
on either board. The function keys F1 F2 F3 Enter ([io4] test/service/coin,
[aime] scan) exist once per cabinet and stay shared.

FW_TEST_REV=<git rev> runs the same fixture against a committed revision; for
revisions whose button.c still defines keyboard_sheet the runner splices that
table in. On a pre-fix revision exactly the cases marked PRE-FIX FAIL must fail;
the 1P cases pin the ring and F1 F2 F3 Enter bytes that have to stay
byte-identical.
"""
import re
import unittest

from native_harness import NativeBuilder, function, no_includes, source, source_files

REPORTER = "Core/Src/usb_reporter.c"
BUTTON = "Core/Src/button.c"
MAIN = "Core/Src/main.c"
COMMANDS = "Core/Src/serial_commands.c"
HEADERS = ("Core/Inc/input_snapshot.h", "Core/Inc/byte_pack.h", "Core/Inc/usb_reporter.h")


def keymap_module():
    parts = [no_includes(source(path)) for path in HEADERS]
    # Up to v1.6.2-beta.3 the one key map lived in button.c.
    legacy = re.search(r"^uint8_t keyboard_sheet\[14\]\s*=\s*\{[^}]*\};", source(BUTTON),
                       flags=re.MULTILINE)
    if legacy is not None:
        parts.append(legacy.group(0))
    parts.append(no_includes(source(REPORTER)))
    return "\n".join(parts)


def keymap_defines():
    # usb_reporter_service() gained the COM-port heartbeat argument with the
    # command-transport fix; older revisions take one argument fewer.
    return ("HAVE_CDC_HEARTBEAT_ARG",) if "uint8_t cdc_heartbeat_active" in source(HEADERS[2]) else ()


class KeyboardKeymapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-keymap-")
        cls.addClassCleanup(cls.builder.cleanup)

    def run_case(self, case):
        exe = self.builder.build("keyboard_keymap", "keyboard_keymap_test.c", keymap_module(),
                                 defines=keymap_defines())
        proc = self.builder.run(exe, case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_1p_rings_and_function_keys_are_byte_identical(self):
        self.run_case(0)

    # PRE-FIX FAIL
    def test_2p_board_sends_the_segatools_2p_numpad_keys(self):
        self.run_case(1)

    def test_1p_heartbeat_passes_only_enter(self):
        self.run_case(2)

    # PRE-FIX FAIL (Enter alone under the heartbeat was already right; the 2P
    # map that returns after it was not)
    def test_2p_heartbeat_passes_only_the_shared_enter(self):
        self.run_case(3)

    # PRE-FIX FAIL
    def test_role_change_never_mixes_the_two_maps(self):
        self.run_case(4)

    # PRE-FIX FAIL (PB10/PB11 sent F5/F6)
    def test_1p_board_select_pins_send_1p_3_and_2p_keypad_star(self):
        self.run_case(5)

    # PRE-FIX FAIL (PB10/PB11 sent F5/F6)
    def test_2p_board_select_pins_send_1p_3_and_2p_keypad_star(self):
        self.run_case(6)

    def test_fixture_rejects_an_unknown_case(self):
        self.run_case(0)  # builds (or reuses) the fixture
        exe = self.builder.exes["keyboard_keymap"]
        self.assertEqual(self.builder.run(exe, 99).returncode, 2)


class KeyboardRoleSourceTests(unittest.TestCase):
    def test_role_is_fixed_before_usb_starts_and_changes_only_before_a_reset(self):
        # The key map may follow USBD_GetControllerRole() without a lock only
        # because the role is set before enumeration and before the scheduler
        # runs the UsbTx task, and SET_CONTROLLER_ROLE changes it only on its
        # way to the reset that re-enumerates the board.
        callers = [path for path in source_files("Core/Src")
                   if "USBD_SetControllerRole(" in source(path)]
        self.assertEqual(callers, [MAIN, COMMANDS])
        main = source(MAIN).replace("\r\n", "\n")
        role = main.index("USBD_SetControllerRole(")
        self.assertEqual(main.count("USBD_SetControllerRole("), 1)
        self.assertLess(main.index("flash_read(Flash.raw_flash);"), role)
        self.assertLess(role, main.index("MX_USB_DEVICE_Init();"))
        self.assertLess(role, main.index("osKernelStart();"))
        commands = source(COMMANDS).replace("\r\n", "\n")
        handler = function(commands, "static void handle_serial_cmd_set_controller_role(")
        self.assertEqual(commands.count("USBD_SetControllerRole("), 1)
        self.assertEqual(handler.count("USBD_SetControllerRole("), 1)
        self.assertLess(handler.index("USBD_SetControllerRole("), handler.index("NVIC_SystemReset();"))

    # PRE-FIX FAIL (the old keyboard path has no role at all)
    def test_keyboard_report_reads_the_role_once(self):
        # One read per report; the fixture's mixing case can only see a second
        # read that splits the ring keys, since the function keys are shared.
        reporter = source(REPORTER).replace("\r\n", "\n")
        service = function(reporter, "static void usb_reporter_keyboard_service(uint8_t heartbeat_active)")
        self.assertEqual(len(re.findall(r"\bUSBD_GetControllerRole\(", reporter)), 1)
        self.assertEqual(service.count("USBD_GetControllerRole()"), 1)


if __name__ == "__main__":
    unittest.main()
