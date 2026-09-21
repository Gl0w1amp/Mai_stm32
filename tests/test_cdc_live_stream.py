"""Which frame the CDC COM port carries: the game's "(.......)" or the IO DLL's FF 01.

No target hardware or flashing. tests/native/cdc_live_stream_test.c runs the
complete usb_reporter.c with the real frame builders (serial_reports.c) and the
real {STAT}/{HALT}/{RSET} and HEART_BEAT handlers (serial_commands.c) against a
fake USB device that records every packet submitted to CDC IN.

The defect: a 0x11 heartbeat from ANY transport made the reporter put binary
AUTO_SCAN frames on the COM port, also while a game had opened that port itself,
enabled touch scan with {STAT} and was parsing ASCII touch frames there. The
game lost touch for as long as the heartbeats kept coming. "Heartbeat first" is
as old as v1.0.0, where only the owner of the COM port could send one; it became
a defect when v1.3.0 made vendor HID a command transport. The Rust IO DLL sends
the heartbeat there every 100 ms and never opens the COM port.

FW_TEST_REV=<git rev> runs the same fixture against a committed revision (the
file layout it needs exists from v1.5.0 on). On a pre-fix revision exactly the
cases marked PRE-FIX FAIL below must fail; the others pin behaviour the fix had
to keep (the CDC IO DLLs, the game alone, the gating) and pass there as well.
"""
import re
import unittest

from native_harness import NativeBuilder, function, no_includes, source

REPORTER = "Core/Src/usb_reporter.c"
REPORTS = "Core/Src/serial_reports.c"
COMMANDS = "Core/Src/serial_commands.c"
TASKS = "Core/Src/app_freertos.c"

HEADERS = ("Core/Inc/input_snapshot.h", "Core/Inc/byte_pack.h",
           "Core/Inc/serial_checksum.h", "Core/Inc/serial_protocol.h",
           "Core/Inc/usb_reporter.h")


def live_stream_module():
    reports = source(REPORTS).replace("\r\n", "\n")
    commands = source(COMMANDS).replace("\r\n", "\n")
    parts = [no_includes(source(path)) for path in HEADERS]
    parts += [function(reports, signature) for signature in (
        "uint8_t serial_reports_build_live_state_frame(uint8_t command,",
        "uint8_t serial_reports_build_touch_scan_frame(const input_snapshot_t *snapshot,",
    )]
    parts.append(no_includes(source(REPORTER)))
    parts.append(re.search(r"^#define[ \t]+HEART_BEAT_HOLD_MS\b.*$", commands,
                           flags=re.MULTILINE).group(0))
    parts += re.findall(r"^static[ \t]+volatile[ \t]+\w+[ \t]+heart_beat_\w*[ \t]*=[^;\n]*;",
                        commands, flags=re.MULTILINE)
    parts.append(re.search(r"typedef struct \{[^{}]*\} serial_command_context_t;",
                           commands).group(0))
    parts += [function(commands, signature) for signature in (
        "void heart_beat_refresh(void)",
        "uint8_t heart_beat_active(void)",
        "static void handle_serial_cmd_heart_beat(const serial_command_context_t *ctx)",
        "void serial_commands_process_legacy_ascii(const uint8_t *rxBuffer,",
    )]
    return "\n".join(parts)


class CdcLiveStreamTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-cdc-live-")
        cls.addClassCleanup(cls.builder.cleanup)

    def run_case(self, case):
        module = live_stream_module()
        # Revisions before the transport-aware heartbeat have no such field.
        context = re.search(r"typedef struct \{[^{}]*\} serial_command_context_t;", module).group(0)
        defines = ("HAVE_CTX_TRANSPORT",) if "transport;" in context else ()
        exe = self.builder.build("cdc_live_stream", "cdc_live_stream_test.c", module, defines=defines)
        proc = self.builder.run(exe, case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    # PRE-FIX FAIL
    def test_heartbeat_does_not_take_the_port_from_the_game(self):
        self.run_case(0)

    def test_heartbeat_without_touch_scan_streams_binary_for_the_cdc_io_dlls(self):
        self.run_case(1)

    def test_touch_scan_without_heartbeat_streams_ascii(self):
        self.run_case(2)

    # PRE-FIX FAIL (its first phase is the defect; the {HALT} hand-back is not)
    def test_halt_and_rset_hand_the_port_back_to_the_binary_stream(self):
        self.run_case(3)

    def test_debug_benchmark_quiet_and_raw34_gating_is_unchanged(self):
        self.run_case(4)

    # PRE-FIX FAIL
    def test_raw34_corner_never_sends_binary_to_the_game(self):
        self.run_case(5)

    # PRE-FIX FAIL
    def test_heartbeat_makes_no_difference_on_a_port_the_game_owns(self):
        self.run_case(6)

    def test_binary_stream_keeps_rate_limit_and_live_latest(self):
        self.run_case(7)

    def test_heartbeat_still_suppresses_the_key_mapping(self):
        self.run_case(8)

    def test_com_port_heartbeat_reclaims_the_port_after_a_game(self):
        self.run_case(9)

    def test_fixture_rejects_an_unknown_case(self):
        self.run_case(0)  # builds (or reuses) the fixture with the right defines
        exe = self.builder.exes["cdc_live_stream"]
        self.assertEqual(self.builder.run(exe, 99).returncode, 2)


class CdcLiveStreamSourceTests(unittest.TestCase):
    def test_usbtx_task_wiring_is_what_the_fixture_replays(self):
        # The fixture calls usb_reporter_service() the way UsbTx_Task does. If
        # the task starts passing something else, the fixture proves nothing.
        task = function(source(TASKS).replace("\r\n", "\n"),
                        "void UsbTx_Task(void const * argument)\n{")
        self.assertRegex(task, r"usb_reporter_service\(debug_flag,\s*debug_stream_mode,\s*"
                               r"heart_beat_active\(\),\s*touch_scan_flag,\s*"
                               r"benchmark_quiet_active\(\)\);")


if __name__ == "__main__":
    unittest.main()
