"""Command transports: where replies go.

No target hardware or flashing. tests/native/command_transport_test.c runs the
complete serial_protocol.c, usb_reporter.c, serial_reports.c and
serial_commands.c - byte-stream parser, dispatch table, every handler, reply
builders, queues and IN endpoints - against fake back ends and a fake USB
device that records every CDC IN packet and vendor HID IN report with the tick
of its submit and of its IN completion.

Defect (0c5a921 and earlier):
- Every command reply went to vendor HID IN. Hosts that write their command to
  the COM port read the reply there and never got it: boot_test.py --app-jump
  (FF 25 ack), the AffineLab C IO DLL's board-info request, the old C config
  tool, touch_hid_monitor.py --cdc. No host sends on the COM port and reads the
  reply on vendor HID, so a reply now goes back the way its command came.

FW_TEST_REV=<git rev> runs the same fixture against a committed revision.
Measured on 0c5a921: exactly the cases marked PRE-FIX FAIL fail (3 of 7); the
others pin behaviour the fix had to keep and pass there as well.
"""
import re
import unittest

from native_harness import NativeBuilder, function, no_includes, source

HEADERS = ("Core/Inc/input_snapshot.h", "Core/Inc/byte_pack.h", "Core/Inc/serial_checksum.h",
           "Core/Inc/serial_protocol.h", "Core/Inc/usb_reporter.h", "Core/Inc/serial_reports.h",
           "Core/Inc/serial_commands.h", "Core/Inc/benchmark.h", "Core/Inc/debug_mode.h",
           "Core/Inc/app_state.h", "Core/Inc/flash.h", "Core/Inc/reset_guard.h",
           "Core/Inc/capsense_uart.h", "Core/Inc/capsense_debug.h", "Core/Inc/capsense.h",
           "Core/Inc/led_types.h", "Core/Inc/led_state.h", "Core/Inc/led_ws2812.h",
           "Core/Inc/dfu_jump.h")
SOURCES = ("Core/Src/serial_protocol.c", "Core/Src/usb_reporter.c", "Core/Src/serial_reports.c",
           "Core/Src/serial_commands.c")
TASKS = "Core/Src/app_freertos.c"


def transport_module():
    return "\n".join(no_includes(source(path).replace("\r\n", "\n")) for path in HEADERS + SOURCES)


def transport_defines(module):
    return ("HAVE_CDC_HEARTBEAT",) if "uint8_t heart_beat_cdc_active(void)" in module else ()


class CommandTransportTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-command-transport-")
        cls.addClassCleanup(cls.builder.cleanup)

    def run_case(self, case):
        module = transport_module()
        exe = self.builder.build("command_transport", "command_transport_test.c", module,
                                 defines=transport_defines(module))
        proc = self.builder.run(exe, case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    # Replies go back on the transport the command came in on.
    # PRE-FIX FAIL
    def test_replies_follow_the_command_transport(self):
        self.run_case(0)

    # PRE-FIX FAIL
    def test_route_is_decided_per_command_and_echoes_stay_on_the_com_port(self):
        self.run_case(1)

    # PRE-FIX FAIL
    def test_cdc_reply_lands_whole_between_binary_stream_frames(self):
        self.run_case(2)

    def test_vendor_replies_never_reach_the_game_port(self):
        self.run_case(3)

    def test_fixture_rejects_an_unknown_case(self):
        self.run_case(3)  # builds (or reuses) the fixture
        exe = self.builder.exes["command_transport"]
        self.assertEqual(self.builder.run(exe, 99).returncode, 2)


class CommandTransportSourceTests(unittest.TestCase):
    def test_command_task_loop_is_what_the_fixture_replays(self):
        # The fixture drains, pops and dispatches the way Command_Task does.
        task = function(source(TASKS).replace("\r\n", "\n"),
                        "void Command_Task(void const * argument)\n{")
        self.assertRegex(task, r"\(void\) serial_command_drain_rx_stream\(\);\s*"
                               r"while \(serial_command_pop\(&rx_frame\)\) \{\s*"
                               r"if \(\(rx_frame\.len != 0u\) && \(rx_frame\.data\[0\] == 0xFFu\)\) \{\s*"
                               r"if \(serial_protocol_frame_valid\(rx_frame\.data, rx_frame\.len\) == 0u\) \{\s*"
                               r"continue;\s*\}\s*"
                               r"serial_commands_process_frame\(&rx_frame, benchmark_cycles64\(\)\);\s*"
                               r"\} else \{\s*"
                               r"serial_commands_process_legacy_ascii\(rx_frame\.data, rx_frame\.len\);")

    def test_replies_only_leave_through_the_router(self):
        # A handler that queued on an endpoint directly would bypass the
        # per-command route. The legacy ASCII echoes are the one exception:
        # they always belong on the COM port.
        commands = source("Core/Src/serial_commands.c").replace("\r\n", "\n")
        reports = source("Core/Src/serial_reports.c").replace("\r\n", "\n")
        legacy = function(commands, "void serial_commands_process_legacy_ascii(const uint8_t *rxBuffer,")
        for text in (commands.replace(legacy, ""), reports):
            self.assertNotIn("usb_reporter_vendor_hid_enqueue(", text)
            self.assertNotIn("usb_reporter_cdc_enqueue_high(", text)
        self.assertEqual(legacy.count("usb_reporter_cdc_enqueue_high("), 2)


if __name__ == "__main__":
    unittest.main()
