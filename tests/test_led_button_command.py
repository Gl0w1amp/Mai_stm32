"""LED_BUTTON (0x14): only the payload lengths that are a known layout render.

No target hardware or flashing. tests/native/led_button_command_test.c runs the
real handler from serial_commands.c on top of the complete real LED engine
(led_state.c) and records what reaches the WS2812 layer.

Defect (v1.0.0 up to v1.6.2-beta.1 and the commits after it): every payload
length from 24 up that was not a known layout was rendered as "24 colour bytes +
Speed". A host that speaks a layout the firmware does not know got garbage
colours and host control instead of being ignored - what firmware up to v1.3.2,
which has no 56-byte layout, shows with an Affine_IO that sends 56 bytes.

Layouts and who sends them:
  24  8 x [R G B]                  AffineLab C DLL (mai2io/src/affine_io.c:200),
                                   Affine_IO Rust CDC fallback
                                   (crates/affine-mai2/src/lib.rs:707,932)
  25  8 x [R G B] + one Speed      documented since v1.0.0, no known sender
  32  8 x [R G B Speed]            documented since v1.3.1, no known sender; it
                                   is the game's own led_gs_update layout
  56  8 x [start RGB, target RGB,  Affine_IO Rust over vendor HID
      Speed]                       (crates/affine-mai2/src/lib.rs:526,1229)
Universals Hub never sends 0x14.

FW_TEST_REV=<revision before the fix> runs the same fixture against the old
handler: the accepted-layout, too-short and no-lock cases pass there as well
(unchanged behaviour); every unknown length from 26 up and the host-timeout case
must fail.
"""
import re
import unittest

from native_harness import NativeBuilder, function, no_includes, source

COMMANDS = "Core/Src/serial_commands.c"
HANDLER = "static void handle_serial_cmd_led_button(const serial_command_context_t *ctx)"
HEADERS = ("Core/Inc/led_types.h", "Core/Inc/input_snapshot.h", "Core/Inc/led_state.h",
           "Core/Inc/serial_protocol.h")
# SERIAL_FRAME_MAX_LEN 64 = FF Cmd Len + 60 payload bytes + checksum.
MAX_PAYLOAD = 60
# Never rendered, before and after the fix.
TOO_SHORT = (0, 1, 23)
# Rendered as garbage before the fix. 255 cannot pass the frame parser; the
# handler still must not act on it.
UNKNOWN = (26, 31, 33, 55, 57, MAX_PAYLOAD, 255)


def led_button_module():
    # led_ws2812.h (which pulls in the HAL) is replaced by the fixture's
    # LED_set()/LED_refresh(), exactly as in the led_state.c fixture.
    cmds = source(COMMANDS).replace("\r\n", "\n")
    parts = [no_includes(source(path).replace("\r\n", "\n")) for path in HEADERS]
    parts.append(no_includes(source("Core/Src/led_state.c").replace("\r\n", "\n")))
    parts += re.findall(r"^#define[ \t]+LED_BUTTON_\w+.*$", cmds, flags=re.MULTILINE)
    parts.append(re.search(r"typedef struct \{[^{}]*\} serial_command_context_t;", cmds).group(0))
    parts.append(function(cmds, HANDLER))
    return "\n".join(parts)


class LedButtonCommandTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-led-button-")
        cls.addClassCleanup(cls.builder.cleanup)

    def run_case(self, case):
        exe = self.builder.build("led_button_command", "led_button_command_test.c",
                                 led_button_module())
        proc = self.builder.run(exe, case)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    # Accepted layouts: byte-for-byte the rendering they had before the fix.
    def test_len_24_rgb_is_shown_at_once(self):
        self.run_case(0)

    def test_len_25_rgb_plus_speed_fades_all_from_the_shown_colour(self):
        self.run_case(1)

    def test_len_32_rgbs_uses_one_speed_per_button(self):
        self.run_case(2)

    def test_len_56_fades_from_the_start_colour_of_the_frame(self):
        self.run_case(3)

    # Everything else: no render, no host control, no lock, no later fade.
    def test_too_short_payload_is_still_ignored(self):
        for length in TOO_SHORT:
            with self.subTest(payload_length=length):
                self.run_case(1000 + length)

    def test_unknown_payload_length_is_ignored(self):
        for length in UNKNOWN:
            with self.subTest(payload_length=length):
                self.run_case(1000 + length)

    def test_every_length_except_24_25_32_56_is_ignored(self):
        self.run_case(4)

    def test_ignored_frame_does_not_restart_the_host_timeout(self):
        self.run_case(5)

    def test_accepted_frame_renders_nothing_when_the_lock_is_unavailable(self):
        self.run_case(6)

    def test_fixture_rejects_an_accepted_length_as_an_ignored_case(self):
        # 1000 + Len is only meaningful for lengths that must be ignored.
        exe = self.builder.build("led_button_command", "led_button_command_test.c",
                                 led_button_module())
        for length in (24, 25, 32, 56):
            self.assertEqual(self.builder.run(exe, 1000 + length).returncode, 2)


class LedButtonDispatchTests(unittest.TestCase):
    def test_opcode_0x14_reaches_this_handler_exactly_once(self):
        protocol = source("Core/Inc/serial_protocol.h")
        self.assertRegex(protocol, r"SERIAL_CMD_LED_BUTTON\s*=\s*0x14\b")
        cmds = source(COMMANDS)
        table = function(cmds, "static const serial_command_entry_t serial_command_table[] =")
        entries = re.findall(r"\{\s*(SERIAL_CMD_\w+)\s*,\s*(\w+)\s*\}", table)
        self.assertEqual([handler for command, handler in entries
                          if command == "SERIAL_CMD_LED_BUTTON"],
                         ["handle_serial_cmd_led_button"])

    def test_handler_never_replies(self):
        # LED_BUTTON is fire-and-forget on every transport: a reply to an
        # ignored frame would be a new frame on vendor HID IN.
        body = function(source(COMMANDS), HANDLER)
        for emitter in ("serial_reply_emit", "sfb_finish_emit", "serial_cdc_tx_enqueue"):
            self.assertNotIn(emitter, body)


if __name__ == "__main__":
    unittest.main()
