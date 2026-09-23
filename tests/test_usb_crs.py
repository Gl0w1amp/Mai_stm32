"""USB clock: HSI48 locked to the host's SOF by the CRS on every boot.

No target hardware. The native case runs the real MX_USB_PCD_Init() and
HAL_PCD_MspInit() from Core/Src/usb.c against a recording RCC/PCD HAL whose
constants come from the vendor headers. The wiring tests check that every boot
path reaches that code, that CubeMX regeneration keeps it and that the HAL
function it calls is built.

Before this fix the app selected HSI48 as the USB clock and never configured
the CRS. The Affine bootloader does configure it, but its HAL_DeInit() before
the jump resets APB1 and the CRS with it. FW_TEST_REV=v1.6.2-beta.3 fails the
native case, the USER CODE test and the only-CRS-user test.
"""
import os
import re
import subprocess
import unittest

from native_harness import ROOT, NativeBuilder, function, no_includes, source

USB_C = "Core/Src/usb.c"
MAIN_C = "Core/Src/main.c"
HAL_CONF = "Core/Inc/stm32g4xx_hal_conf.h"
PCD_C = "Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pcd.c"
RCC_EX_H = "Drivers/STM32G4xx_HAL_Driver/Inc/stm32g4xx_hal_rcc_ex.h"
RCC_EX_C = "Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_rcc_ex.c"
DEVICE_HEADER = "Drivers/CMSIS/Device/ST/STM32G4xx/Include/stm32g431xx.h"
USBD_CONF_C = "Middlewares/Third_Party/AL94_USB_Composite/COMPOSITE/Target/usbd_conf.c"
CONSTANTS = (
    "RCC_CRS_SYNC_SOURCE_USB", "RCC_CRS_SYNC_DIV1", "RCC_CRS_SYNC_POLARITY_RISING",
    "RCC_CRS_RELOADVALUE_DEFAULT", "RCC_CRS_ERRORLIMIT_DEFAULT",
    "RCC_CRS_HSI48CALIBRATION_DEFAULT", "RCC_PERIPHCLK_USB", "RCC_USBCLKSOURCE_HSI48",
)
RELOAD_MACRO = "__HAL_RCC_CRS_RELOADVALUE_CALCULATE"


def text(path):
    return source(path).replace("\r\n", "\n")


def c_files_below(directory):
    """Repo-relative .c files under `directory`, from FW_TEST_REV or the tree."""
    rev = os.environ.get("FW_TEST_REV")
    if rev:
        names = subprocess.check_output(["git", "ls-tree", "-r", "--name-only", rev, directory + "/"],
                                        cwd=ROOT).decode().splitlines()
    else:
        names = [path.relative_to(ROOT).as_posix() for path in (ROOT / directory).rglob("*.c")]
    return sorted(name for name in names if name.endswith(".c"))


def object_macros(*paths):
    macros = {}
    for path in paths:
        for name, value in re.findall(r"^#define\s+(\w+)\s+([^\n/]+?)\s*(?:/\*.*)?$",
                                      text(path), flags=re.MULTILINE):
            macros.setdefault(name, value)
    return macros


def evaluate(name, macros):
    """Value of an object-like HAL/CMSIS macro, e.g. CRS_CFGR_SYNCSRC_1."""
    expr = re.sub(r"\b(?!0x)[A-Za-z_]\w*\b", lambda m: str(evaluate(m.group(0), macros)),
                  macros[name])
    expr = re.sub(r"\b(0x[0-9A-Fa-f]+|\d+)[UuLl]+\b", r"\1", expr)
    if not re.fullmatch(r"[0-9A-Fa-fx()<>| ]+", expr):
        raise ValueError(f"{name}: {expr}")
    return eval(expr)


def hal_defines():
    macros = object_macros(RCC_EX_H, DEVICE_HEADER)
    defines = [f"{name}={evaluate(name, macros):#x}u" for name in CONSTANTS]
    params, body = re.search(rf"#define {RELOAD_MACRO}\(([^)]*)\)\s+(.+)", text(RCC_EX_H)).groups()
    defines.append(f"{RELOAD_MACRO}({params})={body.strip()}")
    return tuple(defines)


def body_of(path, signature):
    return function(text(path), signature + "\n{")


class UsbCrsNativeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.builder = NativeBuilder(prefix="mai-usb-crs-")
        cls.addClassCleanup(cls.builder.cleanup)

    def test_usb_init_syncs_hsi48_to_the_usb_sof(self):
        exe = self.builder.build("usb_crs", "usb_crs_test.c", no_includes(text(USB_C)),
                                 defines=hal_defines())
        proc = self.builder.run(exe, 0)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)


class UsbCrsWiringTests(unittest.TestCase):
    def test_every_boot_runs_the_usb_clock_setup(self):
        # The only exits before MX_USB_PCD_Init() leave the app (DFU request,
        # reset_guard_boot() handing a fault loop to the bootloader). Safe mode,
        # cold boots and the jump from the bootloader all pass through it.
        depth = 0
        unconditional = []
        for line in body_of(MAIN_C, "int main(void)").splitlines():
            if depth == 1:
                unconditional.append(line.strip())
            depth += line.count("{") - line.count("}")
        order = [unconditional.index(call) for call in (
            "reset_guard_boot();", "SystemClock_Config();", "MX_USB_PCD_Init();",
            "MX_USB_DEVICE_Init();", "osKernelStart();")]
        self.assertEqual(order, sorted(order))

        self.assertIn("if (HAL_PCD_Init(&hpcd_USB_FS) != HAL_OK)",
                      body_of(USB_C, "void MX_USB_PCD_Init(void)"))
        # HAL_PCD_Init() calls HAL_PCD_MspInit() directly (no callback
        # registration), and usb.c's definition wins over usbd_conf.c's weak one.
        self.assertIn("#define USE_HAL_PCD_REGISTER_CALLBACKS        0U", text(HAL_CONF))
        self.assertIn("HAL_PCD_MspInit(hpcd);",
                      body_of(PCD_C, "HAL_StatusTypeDef HAL_PCD_Init(PCD_HandleTypeDef *hpcd)"))
        self.assertIn("__weak void HAL_PCD_MspInit(PCD_HandleTypeDef *pcdHandle)", text(USBD_CONF_C))

    def test_crs_setup_is_inside_user_code_so_cubemx_keeps_it(self):
        msp = body_of(USB_C, "void HAL_PCD_MspInit(PCD_HandleTypeDef* pcdHandle)")
        user = re.search(r"/\* USER CODE BEGIN USB_MspInit 1 \*/(.*?)"
                         r"/\* USER CODE END USB_MspInit 1 \*/", msp, flags=re.DOTALL)
        self.assertIsNotNone(user)
        self.assertIn("RCC_CRS_SYNC_SOURCE_USB", user.group(1))
        self.assertIn("HAL_RCCEx_CRSConfig(", user.group(1))
        self.assertNotIn("CRS", msp.replace(user.group(0), ""))

    def test_crs_driver_is_built(self):
        # stm32g4xx_hal_rcc_ex.c is compiled whole while the RCC module is on;
        # CI builds every HAL source (the local Release makefiles list it too).
        self.assertIn("void HAL_RCCEx_CRSConfig(RCC_CRSInitTypeDef *pInit)\n{", text(RCC_EX_C))
        self.assertIn("#define HAL_RCC_MODULE_ENABLED", text(HAL_CONF))
        workflow = text(".github/workflows/build-stm32.yml")
        self.assertIn('HAL_SRCS = $(shell find ../Drivers/STM32G4xx_HAL_Driver/Src -name "*.c")',
                      workflow)
        self.assertIn("ALL_CSRCS = $(CSRCS) $(HAL_SRCS)", workflow)

    def test_only_the_usb_clock_setup_touches_the_crs(self):
        users = [path for directory in ("Core", "Middlewares/Third_Party/AL94_USB_Composite")
                 for path in c_files_below(directory)
                 if re.search(r"HAL_RCCEx_CRS|__HAL_RCC_CRS_|\bCRS->", text(path))]
        self.assertEqual(users, [USB_C])


if __name__ == "__main__":
    unittest.main()
