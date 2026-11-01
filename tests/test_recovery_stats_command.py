"""GET_RECOVERY_STATS (0x2C) wire layout; no target hardware or flashing.

The fault record and the recovery counters added for the LED, capsense and USB
self-recovery paths are only useful if a host can read them, and only safe if
reading them changes no frame a host already parses. The fixture runs the real
handlers from serial_commands.c through the real frame builder from
serial_reports.c against fake stats sources and a fake reply queue.
"""
import re
import unittest

from native_harness import NativeBuilder, function, no_includes, source

RETIRED_OPCODES = {0x17, 0x1C, 0x1D, 0x1E, 0x1F, 0x20}
HEADERS = ("serial_protocol.h", "serial_checksum.h", "input_snapshot.h", "serial_reports.h",
           "reset_guard.h", "capsense_uart.h", "capsense_debug.h", "led_ws2812.h", "usb_reporter.h",
           "button.h")
BUILDER = ("void sfb_begin(", "void sfb_put(", "void sfb_put_u8(", "void sfb_finish_emit(",
           "uint8_t serial_stats_reset_guard(")
HANDLERS = ("get_capsense_uart_stats", "get_usb_cdc_stats", "get_touch_hid_stats",
            "get_capsense_debug_stats", "get_recovery_stats")


def recovery_stats_module():
    cmds = source("Core/Src/serial_commands.c").replace("\r\n", "\n")
    reports = source("Core/Src/serial_reports.c").replace("\r\n", "\n")
    parts = [no_includes(source("Core/Inc/" + name).replace("\r\n", "\n")) for name in HEADERS]
    parts += re.findall(r"^#define[ \t]+RECOVERY_STATS_\w+.*$", cmds, flags=re.MULTILINE)
    parts.append(re.search(r"typedef struct \{[^{}]*\} serial_command_context_t;", cmds).group(0))
    parts += [function(reports, signature) for signature in BUILDER]
    parts += [function(cmds, f"static void handle_serial_cmd_{name}(const serial_command_context_t *ctx)")
              for name in HANDLERS]
    return "\n".join(parts)


def vendor_report_size():
    return re.search(r"^#define[ \t]+USB_REPORTER_VENDOR_REPORT_SIZE[ \t]+(\d+)u?\b",
                     source("Core/Src/usb_reporter.c"), flags=re.MULTILINE).group(1)


def opcodes():
    body = re.search(r"typedef enum serial_cmd \{(.*?)\} serial_cmd_t;",
                     source("Core/Inc/serial_protocol.h"), flags=re.DOTALL).group(1)
    return [(name, int(value, 16)) for name, value in re.findall(r"(SERIAL_CMD_\w+)\s*=\s*(0x[0-9A-Fa-f]+)", body)]


class RecoveryStatsCommandTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-recovery-stats-")
        cls.addClassCleanup(cls.builder.cleanup)

    def run_case(self, case):
        exe = self.builder.build("recovery_stats", "recovery_stats_test.c", recovery_stats_module(),
                                 defines=(f"VENDOR_REPORT_SIZE={vendor_report_size()}u",))
        proc = self.builder.run(exe, case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_reply_layout_version_1_is_byte_exact_and_fits_one_report(self):
        self.run_case(0)

    def test_flags_and_all_zero_reply(self):
        self.run_case(1)

    def test_request_with_payload_is_ignored_and_never_resets_anything(self):
        self.run_case(2)

    def test_existing_stats_frames_are_unchanged(self):
        self.run_case(3)

    def test_opcode_is_unique_and_not_a_retired_one(self):
        codes = opcodes()
        values = [value for _, value in codes]
        self.assertEqual(dict(codes)["SERIAL_CMD_GET_RECOVERY_STATS"], 0x2C)
        self.assertEqual(len(values), len(set(values)), "duplicate opcode in serial_cmd_t")
        # Old host tools may still send the removed calibration opcodes.
        self.assertFalse(RETIRED_OPCODES & set(values))

    def test_command_is_dispatched_exactly_once(self):
        cmds = source("Core/Src/serial_commands.c")
        table = function(cmds, "static const serial_command_entry_t serial_command_table[] =")
        entries = re.findall(r"\{\s*(SERIAL_CMD_\w+)\s*,\s*(\w+)\s*\}", table)
        self.assertIn(("SERIAL_CMD_GET_RECOVERY_STATS", "handle_serial_cmd_get_recovery_stats"), entries)
        # Dispatch stops at the first match, so a second entry would be dead code.
        commands = [command for command, _ in entries]
        self.assertEqual(len(commands), len(set(commands)))


if __name__ == "__main__":
    unittest.main()
