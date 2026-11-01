"""Command transports: where replies go, when resets happen, when debug mode is allowed.

No target hardware or flashing. tests/native/command_transport_test.c runs the
complete serial_protocol.c, usb_reporter.c, serial_reports.c and
serial_commands.c - byte-stream parser, dispatch table, every handler, reply
builders, queues and IN endpoints - against fake back ends and a fake USB
device that records every CDC IN packet and vendor HID IN report with the tick
of its submit and of its IN completion.

Defects (0c5a921 and earlier):
- Every command reply went to vendor HID IN. Hosts that write their command to
  the COM port read the reply there and never got it: boot_test.py --app-jump
  (FF 25 ack), the AffineLab C IO DLL's board-info request, the old C config
  tool, touch_hid_monitor.py --cdc. No host sends on the COM port and reads the
  reply on vendor HID, so a reply now goes back the way its command came.
- RESET, SET_CONTROLLER_ROLE, JUMP_TO_DFU and JUMP_TO_BOOTLOADER reset a blind
  100/200 ms after queueing the ack. They now reset once the ack has left
  (IN completion) plus a read grace, bounded by the old delay.
- TO_DEBUG_MODE was accepted during a game session: RAW_34 stopped the MI_01
  report the IO DLL plays on, and every debug mode silenced the COM port's live
  stream. It is now refused (ok=0, nothing changes) while an IO DLL heartbeats
  or a game reads the COM port with touch scan on, and a heartbeat or the
  game's {RSET} {HALT} {STAT} ends a debug mode that is already on.
- EXIT_DEBUG_MODE always restored, also after a game session had ended debug
  mode: the Hub's late exit forced the button LEDs back to the local mode in
  the middle of the game. It now restores only while debug mode is on.
- The focus debug stream sent each JustFloat frame as two CDC packets (floats,
  then VOFA's tail): a full low queue kept the floats and dropped the tail,
  and an ack to a COM-port command could land between the two. One packet now.

FW_TEST_REV=<git rev> runs the same fixture against a committed revision.
Measured on 0c5a921: exactly the cases marked PRE-FIX FAIL fail, plus the
source check for the blind delay (12 of 20); the others pin behaviour the
fixes had to keep and pass there as well.
"""
import re
import unittest

from native_harness import NativeBuilder, function, no_includes, source

HEADERS = ("Core/Inc/input_snapshot.h", "Core/Inc/byte_pack.h", "Core/Inc/serial_checksum.h",
           "Core/Inc/serial_protocol.h", "Core/Inc/usb_reporter.h", "Core/Inc/serial_reports.h",
           "Core/Inc/serial_commands.h", "Core/Inc/benchmark.h", "Core/Inc/debug_mode.h",
           "Core/Inc/app_state.h", "Core/Inc/flash.h", "Core/Inc/reset_guard.h", "Core/Inc/button.h",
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

    # PRE-FIX FAIL
    def test_focus_frames_stay_whole_around_com_port_acks(self):
        self.run_case(4)

    # Reset and jump commands wait for their ack.
    # PRE-FIX FAIL
    def test_reset_and_jump_follow_the_ack_completion(self):
        self.run_case(10)

    def test_uncollected_ack_still_resets_within_the_old_delay(self):
        self.run_case(11)

    # PRE-FIX FAIL
    def test_bootloader_jump_over_cdc_waits_for_its_ack_not_the_stream(self):
        self.run_case(12)

    # Debug mode and game sessions.
    # PRE-FIX FAIL
    def test_debug_mode_refused_during_an_io_dll_session(self):
        self.run_case(20)

    # PRE-FIX FAIL
    def test_debug_mode_refused_while_a_game_reads_the_com_port(self):
        self.run_case(21)

    def test_debug_mode_accepted_once_the_game_has_gone(self):
        self.run_case(22)

    def test_debug_mode_over_the_com_port_is_its_owner_asking(self):
        self.run_case(23)

    # PRE-FIX FAIL
    def test_heartbeat_ends_debug_mode(self):
        self.run_case(24)

    # PRE-FIX FAIL
    def test_game_start_commands_end_debug_mode(self):
        self.run_case(25)

    def test_exit_debug_mode_and_plain_heartbeats_are_unchanged(self):
        self.run_case(26)

    # PRE-FIX FAIL
    def test_late_exit_debug_mode_changes_nothing(self):
        self.run_case(27)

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

    def test_reset_and_jump_handlers_have_no_blind_delay_left(self):
        commands = source("Core/Src/serial_commands.c").replace("\r\n", "\n")
        for name in ("reset", "set_controller_role", "jump_to_dfu", "jump_to_bootloader"):
            body = function(commands, f"static void handle_serial_cmd_{name}(const serial_command_context_t *ctx)")
            self.assertNotIn("osDelay(", body, name)
            self.assertRegex(body, r"serial_wait_ack_sent\(ctx->transport, (RESET|JUMP)_ACK_WAIT_MS\);", name)
        self.assertRegex(commands, r"#define RESET_ACK_WAIT_MS 100u")
        self.assertRegex(commands, r"#define JUMP_ACK_WAIT_MS 200u")


if __name__ == "__main__":
    unittest.main()
