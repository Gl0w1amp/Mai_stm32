# Mai STM32 Firmware

Mai STM32 is firmware for an STM32G431-based controller that scans capacitive
touch and buttons, drives LED outputs, and exposes USB CDC + HID interfaces.

## What this repo contains

- Core firmware source and FreeRTOS tasks
- USB composite device stack (CDC ACM + HID)
- LED control (WS2812 data and FET PWM)
- Touch and button scanning with persistent settings in flash
- DFU jump support for firmware updates

## Quick start

1. Import the existing STM32CubeIDE project and build the checked-in sources.
2. Do **not** regenerate the project from `Curva_G431_Mai.ioc`: it records the
   MCU pin/peripheral setup, but the custom HID/Vendor/Touch composite USB
   extension is maintained in checked-in code and is not fully expressible by
   the CubeMX plugin.
3. For the reproducible local path, run
   `powershell -ExecutionPolicy Bypass -File scripts/build_firmware.ps1`.
   For a build you intend to flash, do not pass `-NoVersionUpdate`: the script
   regenerates `Core/Inc/app_version.h` (gitignored) from `git describe`. A raw
   `make` or an IDE build embeds whatever stale version that file holds, and the
   Universals Hub then offers an "update" that overwrites the bench build.
4. Flash test builds through the Affine bootloader, never around it: use the
   Universals Hub local flash, or `tools/boot_test.py` from the bootloader
   repository, for example
   `py <bootloader repo>/tools/boot_test.py <COM port> flash Release/Curva_G431_Mai_Patched.bin --app-jump --run --wait-app --app-pid 0x52A5`
   (`--app-jump` sends command `0x25` so a running application reboots into the
   bootloader; pass `--app-pid 0x52A6` for a 2P board).

!!! warning "ST-LINK and ST DFU are for recovery only"
    The Affine bootloader occupies `0x08000000`-`0x08005FFF`; the application is
    linked for `0x08006000` (`STM32G431CBUX_BOOTLOADER_APP.ld`). Writing the
    application `.bin` at `0x08000000` overwrites the bootloader. Written at
    `0x08006000` it leaves the bootloader intact, but the bootloader starts an
    application only when the CRC in its own boot metadata (`0x0801E000`) matches
    the image, and a raw flash write does not update that metadata. The same
    applies to the ST system DFU reached with `JUMP_TO_DFU` (`0x21`). Use these
    paths only to restore a bootloader or to attach a debugger.

## Documentation

- [USB Endpoint Layout](usb-endpoints.md)
- [Communication Commands](communication-commands.md)
- [Touch HID Protocol](touch-hid-protocol.md)
- [Runtime Recovery](runtime-recovery.md)
- [Publishing Test Firmware](releasing.md)

## Repository layout

- `Core/` application code and tasks
- `Drivers/` STM32 HAL/CMSIS
- `Middlewares/` USB composite and FreeRTOS sources
- `docs/` MkDocs documentation
