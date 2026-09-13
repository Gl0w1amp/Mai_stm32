"""Execute firmware C with fake peripherals; no target hardware or flashing.

The touch fixture isolates framing/acquisition from the sensor/RTOS tasks. LED
fixtures compile the complete driver/parser modules. FW_TEST_REV can select a
Git revision to verify that these behavioral regressions fail before the fix.
"""
import ctypes
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "tests" / "native"


def source(path):
    rev = os.environ.get("FW_TEST_REV")
    if rev:
        return subprocess.check_output(["git", "show", f"{rev}:{path}"], cwd=ROOT).decode()
    return (ROOT / path).read_text(encoding="utf-8")


def no_includes(text):
    return re.sub(r'^#include .*$', '', text, flags=re.MULTILINE)


def function(text, signature):
    start = text.index(signature)
    opening = text.index("{", start)
    depth = 0
    for index in range(opening, len(text)):
        depth += (text[index] == "{") - (text[index] == "}")
        if depth == 0:
            return text[start:index + 1]
    raise ValueError(signature)


class RuntimeRecoveryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix="mai-runtime-")
        cls.addClassCleanup(cls.tmp.cleanup)
        cls.out = Path(cls.tmp.name)
        cc = os.environ.get("HOST_CC") or shutil.which("gcc") or shutil.which("cc")
        if not cc and Path(r"C:\msys64\mingw64\bin\gcc.exe").is_file():
            cc = r"C:\msys64\mingw64\bin\gcc.exe"
        if not cc:
            raise RuntimeError("A native C compiler is required (set HOST_CC)")
        cls.env = os.environ.copy()
        cls.env["PATH"] = str(Path(cc).parent) + os.pathsep + cls.env["PATH"]
        if os.name == "nt":
            ctypes.windll.kernel32.SetErrorMode(0x8003)
        touch = source("Core/Src/capsense_uart.c")
        touch = no_includes(touch.split("#define CAPSENSE_CONSECUTIVE_FAILURE_RESET_THRESHOLD")[0]) + "\n" + "\n".join(
            function(touch, signature) for signature in (
                "static bool capsense_data_proc(uint8_t *uart_dma_buffer){",
                "static bool capsense_data_proc_legacy(uint8_t *uart_dma_buffer){",
            )
        )
        modules = {
            "touch": touch,
            "ws2812": no_includes(source("Core/Src/led_ws2812.c")),
            "mai2led": source("Core/Inc/mai2led.h") + no_includes(source("Core/Src/mai2led.c")),
        }
        # The target HAL supplies a weak no-op error callback when the driver
        # does not override it (as on the pre-fix revision).
        if "void HAL_TIM_ErrorCallback(" not in modules["ws2812"]:
            modules["ws2812"] += "\nvoid HAL_TIM_ErrorCallback(TIM_HandleTypeDef *h) {}\n"
        cls.exes = {}
        for name, module in modules.items():
            template = (FIXTURES / (name + "_test.c")).read_text(encoding="utf-8")
            for hint in ((0, 1, 2) if name == "touch" else (0,)):
                key = name + str(hint)
                path = cls.out / (key + ".c")
                exe = cls.out / (key + (".exe" if os.name == "nt" else ""))
                path.write_text(template.replace("/* FIRMWARE_MODULE */", module), encoding="utf-8")
                proc = subprocess.run([cc, "-std=c11", "-O2", f"-DCAPSENSE_UART_PROTOCOL_HINT={hint}",
                                       str(path), "-o", str(exe)], env=cls.env,
                                      capture_output=True, text=True, timeout=30)
                if proc.returncode:
                    raise RuntimeError(proc.stderr)
                cls.exes[key] = exe

    def run_case(self, module, case, hint=0):
        proc = subprocess.run([str(self.exes[module + str(hint)]), str(case)],
                              env=self.env, capture_output=True, text=True, timeout=5)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_legacy_checksum_collision_is_deferred_then_resolved(self):
        self.run_case("touch", 0)

    def test_checksum_zero_prefix_does_not_lock_as_legacy(self):
        self.run_case("touch", 1)

    def test_rolling_checksum_and_fragmentation(self):
        self.run_case("touch", 2)

    def test_locked_checksum_rejects_corruption_without_legacy_fallback(self):
        self.run_case("touch", 3)

    def test_known_checksum_board_accepts_ambiguous_idle(self):
        self.run_case("touch", 4, hint=1)

    def test_known_legacy_board_accepts_ambiguous_idle(self):
        self.run_case("touch", 5, hint=2)

    def test_lost_led_completion_recovers_latest_color(self):
        self.run_case("ws2812", 0)

    def test_led_error_is_recovered_in_task_not_isr(self):
        self.run_case("ws2812", 1)

    def test_led_stop_failure_keeps_buffer_owned(self):
        self.run_case("ws2812", 2)

    def test_led_busy_and_start_failure_recover(self):
        self.run_case("ws2812", 3)

    def test_led_fast_completion_and_tick_wrap(self):
        self.run_case("ws2812", 4)

    def test_uart_led_compatibility_commands(self):
        self.run_case("mai2led", 0)

    def test_uart_led_unknown_and_bad_length_remain_rejected(self):
        self.run_case("mai2led", 1)

    def test_uart_led_fragmented_escaped_color_and_ordered_replies(self):
        self.run_case("mai2led", 2)
