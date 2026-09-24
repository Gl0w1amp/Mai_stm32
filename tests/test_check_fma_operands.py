"""S1: scripts/check_fma_operands.py tells the baseline update's FMA variants
apart by operand role (docs/touch-trace.md "Replay identity"); no target
hardware or flashing.

The offline replay of a touch trace is only bit-exact when it rounds the
baseline update the way the image does. The check reads that from the
disassembly: here from recorded objdump text edited into each variant, and,
when the ARM toolchain is installed, from capsense_core.c compiled with the
Release flags.
"""
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import check_fma_operands as s1  # noqa: E402

# objdump -d -r -z --no-show-raw-insn of capsense_process_standard_block,
# capsense_core.o from GNU Tools for STM32 13.3.rel1 -Os (v1.7.0-beta.2).
FUSED_BASELINE = """\
Disassembly of section .text.capsense_process_standard_block:

00000000 <capsense_process_standard_block>:
   0:\tstmdb\tsp!, {r4, r5, r6, r7, r8, r9, lr}
   4:\tldr\tr7, [pc, #120]\t@ (80 <capsense_process_standard_block+0x80>)
   6:\tldr.w\tip, [pc, #136]\t@ 90 <capsense_process_standard_block+0x90>
   a:\tldr\tr5, [pc, #120]\t@ (84 <capsense_process_standard_block+0x84>)
   c:\tvldr\ts13, [pc, #120]\t@ 88 <capsense_process_standard_block+0x88>
  10:\tvldr\ts12, [pc, #120]\t@ 8c <capsense_process_standard_block+0x8c>
  14:\tldr.w\tlr, [pc, #124]\t@ 94 <capsense_process_standard_block+0x94>
  18:\tadd\tr1, r0
  1a:\tsub.w\tr8, r7, #72\t@ 0x48
  1e:\tcmp\tr1, r0
  20:\tbgt.n\t26 <capsense_process_standard_block+0x26>
  22:\tldmia.w\tsp!, {r4, r5, r6, r7, r8, r9, pc}
  26:\tldrb\tr4, [r7, r0]
  28:\tldrh.w\tr6, [r5, r4, lsl #1]
  2c:\tldrh.w\tr3, [ip, r4, lsl #1]
  30:\tcbnz\tr6, 36 <capsense_process_standard_block+0x36>
  32:\tstrh.w\tr3, [r5, r4, lsl #1]
  36:\tldrh.w\tr6, [r5, r4, lsl #1]
  3a:\tadd.w\tr9, r2, r6
  3e:\tcmp\tr9, r3
  40:\tble.n\t66 <capsense_process_standard_block+0x66>
  42:\tvmov\ts15, r6
  46:\tvcvt.f32.s32\ts14, s15
  4a:\tvmov\ts15, r3
  4e:\tvcvt.f32.s32\ts15, s15
  52:\tvmul.f32\ts15, s15, s13
  56:\tvfma.f32\ts15, s14, s12
  5a:\tvcvt.u32.f32\ts15, s15
  5e:\tvmov\tr6, s15
  62:\tstrh.w\tr6, [r5, r4, lsl #1]
  66:\tldrh.w\tr4, [r5, r4, lsl #1]
  6a:\tldrh.w\tr6, [r8, r0, lsl #1]
  6e:\tsubs\tr3, r3, r4
  70:\tcmp\tr6, r3
  72:\tite\tge
  74:\tmovge\tr3, #0
  76:\tmovlt\tr3, #1
  78:\tstrb.w\tr3, [lr, r0]
  7c:\tadds\tr0, #1
  7e:\tb.n\t1e <capsense_process_standard_block+0x1e>
  80:\t.word\t0x00000048
\t\t\t80: R_ARM_ABS32\tFlash
  84:\t.word\t0x00000000
\t\t\t84: R_ARM_ABS32\tcapsense_baseline
  88:\t.word\t0x3e4ccccd
  8c:\t.word\t0x3f4ccccd
  90:\t.word\t0x00000000
\t\t\t90: R_ARM_ABS32\tTouch
  94:\t.word\t0x00000000
\t\t\t94: R_ARM_ABS32\tcapsense_touch_status
"""

MUL_FMA = ("  52:\tvmul.f32\ts15, s15, s13\n  56:\tvfma.f32\ts15, s14, s12\n"
           "  5a:\tvcvt.u32.f32\ts15, s15\n")
# What swapping the two products in the source gives: baseline * 0.8f rounded,
# raw * 0.2f fused.
FUSED_RAW = FUSED_BASELINE.replace(MUL_FMA, "  52:\tvmul.f32\ts14, s14, s12\n  56:\tvfma.f32\ts14, s15, s13\n"
                                            "  5a:\tvcvt.u32.f32\ts15, s14\n")
# -ffp-contract=off: vmla rounds the product before the add.
UNFUSED = FUSED_BASELINE.replace("vfma.f32", "vmla.f32")
# The image's instructions and constants, but the two samples trade places
# (raw * 0.8f fused, baseline * 0.2f rounded): only the operand roles show it.
SWAPPED_ROLES = FUSED_BASELINE.replace("  42:\tvmov\ts15, r6\n", "  42:\tvmov\ts15, r3\n", 1) \
    .replace("  4a:\tvmov\ts15, r3\n", "  4a:\tvmov\ts15, r6\n", 1)

TOOLCHAIN_DIRS = (
    r"C:\ST\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools."
    r"gnu-tools-for-stm32.13.3.rel1.win32_1.0.0.202411081344\tools\bin",
)
INCLUDES = ("Core/Inc", "Drivers/STM32G4xx_HAL_Driver/Inc", "Drivers/CMSIS/Device/ST/STM32G4xx/Include",
            "Drivers/CMSIS/Include", "Middlewares/Third_Party/FreeRTOS/Source/include",
            "Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS",
            "Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F")


def arm_tool(name):
    found = shutil.which(name)
    if found:
        return found
    for directory in TOOLCHAIN_DIRS:
        candidate = Path(directory, name + (".exe" if os.name == "nt" else ""))
        if candidate.is_file():
            return str(candidate)
    return None


class VariantTests(unittest.TestCase):
    def variant(self, text):
        sites = s1.analyze(text)
        self.assertEqual(len(sites), 1, sites)
        return sites[0]

    def test_the_image_is_fused_baseline_with_named_operands(self):
        _, addr, variant, stored, raw = self.variant(FUSED_BASELINE)
        self.assertEqual((addr, variant, stored, raw), (0x62, "fused-baseline", "capsense_baseline", "Touch"))
        self.assertEqual(s1.check(s1.analyze(FUSED_BASELINE)), [])

    def test_the_other_fusion_is_told_apart(self):
        self.assertEqual(self.variant(FUSED_RAW)[2], "fused-raw")
        self.assertTrue(s1.check(s1.analyze(FUSED_RAW)))

    def test_no_fusion_is_told_apart(self):
        self.assertEqual(self.variant(UNFUSED)[2], "unfused")
        self.assertTrue(s1.check(s1.analyze(UNFUSED)))

    def test_matching_mnemonics_with_other_operand_roles_fail(self):
        self.assertNotEqual(SWAPPED_ROLES, FUSED_BASELINE)
        self.assertEqual(self.variant(SWAPPED_ROLES)[2], "unknown")
        self.assertTrue(s1.check(s1.analyze(SWAPPED_ROLES)))

    def test_no_baseline_update_fails(self):
        text = FUSED_BASELINE.replace("  62:\tstrh.w\tr6, [r5, r4, lsl #1]\n", "")
        self.assertEqual(s1.analyze(text), [])
        self.assertTrue(s1.check([]))


class ReleaseBuildTests(unittest.TestCase):
    def test_capsense_core_built_with_the_release_flags_is_fused_baseline(self):
        gcc, objdump, nm = (arm_tool(n) for n in ("arm-none-eabi-gcc", "arm-none-eabi-objdump",
                                                   "arm-none-eabi-nm"))
        if None in (gcc, objdump, nm):
            self.skipTest("arm-none-eabi toolchain not found")
        with tempfile.TemporaryDirectory() as tmp:
            obj = Path(tmp, "capsense_core.o")
            proc = subprocess.run([gcc, str(ROOT / "Core/Src/capsense_core.c"), "-mcpu=cortex-m4", "-std=gnu18",
                                   "-DUSE_HAL_DRIVER", "-DSTM32G431xx", "-DSTM32_THREAD_SAFE_STRATEGY=4", "-c",
                                   "-Os", "-ffunction-sections", "-fdata-sections", "-Wall", "--specs=nano.specs",
                                   "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard", "-mthumb",
                                   *[f"-I{ROOT / d}" for d in INCLUDES], "-o", str(obj)],
                                  capture_output=True, text=True, timeout=120)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            proc = subprocess.run([sys.executable, "-B", str(ROOT / "scripts/check_fma_operands.py"),
                                   "--objdump", objdump, "--nm", nm, str(obj)],
                                  capture_output=True, text=True, timeout=120)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("fused-baseline (capsense_baseline <- Touch)", proc.stdout)

    def test_both_image_builds_run_the_check(self):
        workflow = (ROOT / ".github/workflows/build-stm32.yml").read_text(encoding="utf-8")
        self.assertIn("../scripts/check_fma_operands.py Curva_G431_Mai.elf", workflow)
        script = (ROOT / "scripts/build_firmware.ps1").read_text(encoding="utf-8")
        self.assertIn("check_fma_operands.py", script)


if __name__ == "__main__":
    unittest.main()
