"""Legacy maimai ASCII touch-panel init: the echoes must reach the COM port.

No target hardware or flashing. When the game talks to the controller directly
(no IO DLL: it opens the controller's CDC COM port itself), its start-up check
sends {RSET} {HALT}, a ratio and a sensitivity command per sensor, then {STAT},
and waits for a "(....)" echo of every ratio/sensitivity command. Firmware
v1.3.0..v1.4.1 queued those echoes on vendor HID instead of the COM port: the
game retried 3 x 3 s, showed the touch sensor as BAD and stopped with error
3300/3301 ("cannot pass the self-check"). v1.5.0 (141e850) fixed the routing.

FW_TEST_REV=v1.4.0 (or v1.3.0, v1.4.1) must FAIL here; v1.5.0 and later pass.
"""
import re
import unittest

from native_harness import NativeBuilder, no_includes, source

COMMANDS = "Core/Src/serial_commands.c"
# Older revisions routed the echo through this helper; it is where the
# regression lived, so it is compiled in whenever the revision has it.
ROUTING_HOMES = ("Core/Src/app_freertos.c", "Core/Src/usb_reporter.c")


def definition(text, signature):
    match = re.search(re.escape(signature) + r"[^;{]*?\)\s*\{", text)
    if match is None:
        raise ValueError(signature)
    depth = 0
    for index in range(match.end() - 1, len(text)):
        depth += (text[index] == "{") - (text[index] == "}")
        if depth == 0:
            return text[match.start():index + 1]
    raise ValueError(signature)


def legacy_ascii_module():
    protocol = no_includes(source("Core/Src/serial_protocol.c"))
    defines = [name for name, symbol in (("NEED_CRITICAL_SECTION", "critical_section_enter"),
                                         ("NEED_CHECKSUM_HELPER", "serial_checksum_sum"),
                                         ("NEED_CALIB_CANCEL", "capsense_calibration_request_cancel"))
               if symbol in protocol]
    routing = ""
    for path in ROUTING_HOMES:
        try:
            text = source(path)
        except Exception:  # noqa: BLE001 - the file does not exist at this revision
            continue
        if "\nuint8_t serial_cdc_tx_enqueue_high(const uint8_t *buf" in text:
            if "static uint8_t usb_tx_enqueue_high(" in text:
                routing += definition(text, "static uint8_t usb_tx_enqueue_high(") + "\n"
            # Since replies follow their command's transport, the helper routes
            # by the transport of the binary command being dispatched.
            routing += "\n".join(re.findall(r"^static[ \t]+uint8_t[ \t]+reply_transport\b[^;\n]*;",
                                            text, flags=re.MULTILINE)) + "\n"
            routing += definition(text, "uint8_t serial_cdc_tx_enqueue_high(const uint8_t *buf") + "\n"
            break
    commands = source(COMMANDS)
    # {STAT} {HALT} {RSET} end debug mode on revisions that have the helpers.
    debug_exit = [definition(commands, signature) for signature in (
        "static void serial_debug_mode_leave(",
        "static void serial_debug_mode_end_for_game(") if signature in commands]
    module = "\n".join((
        no_includes(source("Core/Inc/serial_protocol.h")),
        no_includes(source("Core/Inc/input_snapshot.h")),
        protocol,
        "uint8_t serial_cdc_tx_enqueue_high(const uint8_t *buf, uint16_t len);",
        routing,
        *debug_exit,
        definition(commands, "void serial_commands_process_legacy_ascii("),
    ))
    return module, tuple(defines)


class LegacyAsciiEchoTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-ascii-")
        cls.addClassCleanup(cls.builder.cleanup)

    def run_case(self, case):
        module, defines = legacy_ascii_module()
        exe = self.builder.build("legacy_ascii", "legacy_ascii_test.c", module, defines=defines)
        proc = self.builder.run(exe, case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_game_touch_init_is_echoed_on_the_com_port(self):
        self.run_case(0)

    def test_echo_survives_byte_by_byte_delivery(self):
        self.run_case(1)


if __name__ == "__main__":
    unittest.main()
