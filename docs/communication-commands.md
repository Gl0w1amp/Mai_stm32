# Communication Commands

This page documents the command protocol implemented by the firmware. The binary
and legacy frame formats are shared across transports, but the primary command
transport is now the Vendor HID Command interface.

The device still exposes a USB CDC ACM interface for compatibility and legacy
live output. CDC OUT accepts older command senders and app-jump requests. A
command is answered on the transport it came in on: Vendor HID OUT on Vendor
HID IN, the COM port on the COM port. Firmware v1.3.0 up to v1.6.2-beta.3 sent
every response to Vendor HID IN, so hosts that write commands to the COM port
got none.

## Protocol Overview

- **Primary interface**: Vendor HID Command, usage page `0xFFCA`, usage `0x0002`
- **Vendor HID report size**: 64-byte firmware reports
- **Windows HID buffer size**: 65 bytes, with `report[0] = 0`
- **Compatibility interface**: USB CDC ACM OUT for old command senders and app-jump
- **CDC IN policy**: the live touch stream, the legacy ASCII echoes, and the
  responses to commands that came in on CDC OUT, one whole frame per packet
- **Endianness**: Little-endian for multi-byte values
- **Direction**:
    - Host -> Device: Vendor HID OUT commands, or CDC OUT compatibility commands
    - Device -> Host: command responses on the transport the command came in on
    - Device -> Host: CDC IN legacy/live touch and status streams

The firmware supports two command formats:
1.  **Binary Protocol**: Frames starting with `0xFF`. Used for all modern features.
2.  **Legacy ASCII Protocol**: Frames starting with `{` (`0x7B`). Used for basic compatibility with some tools.

---

## Binary Protocol (0xFF)

### Frame Format

All binary commands follow this structure:

| Offset | Field    | Size | Description                                      |
|:-------|:---------|:-----|:-------------------------------------------------|
| 0      | Start    | 1    | Fixed `0xFF`                                     |
| 1      | Cmd      | 1    | Command ID                                       |
| 2      | Len      | 1    | Length of the Payload                            |
| 3      | Payload  | Len  | Command-specific data                            |
| 3+Len  | Checksum | 1    | Sum of bytes `0` to `2+Len` (modulo 256)         |

For Vendor HID, the firmware frame starts at byte `0` of the 64-byte report. On
Windows HID APIs, hosts usually read/write a 65-byte buffer with a leading report
ID byte. Because this collection uses report ID `0`, the command frame starts at
host buffer offset `1` and the remaining bytes are zero padding.

### LED Commands

Control the on-board LEDs and external lighting.

| Cmd  | Name | Payload | Description |
|:-----|:-----|:--------|:------------|
| `0x02` | `LED` | *Reserved* | Reserved for future use. |
| `0x14` | `LED_BUTTON` | Exactly 24, 25, 32 or 56 bytes | Update Button LEDs (8 LEDs). No response. The payload length selects the layout and must match one of them exactly:<br>**24 - legacy payload**: 24 bytes RGB data (8 x 3 bytes), shown immediately.<br>**25 - legacy payload + Speed**: 24 bytes RGB data followed by 1 byte global Speed; fade starts from current firmware color.<br>**32 - RGBS payload**: 32 bytes RGBS data (8 x 4 bytes), one Speed per button; fade starts from current firmware color.<br>**56 - explicit fade payload**: 56 bytes start RGB + target RGB + Speed (8 x 7 bytes), matching the official start-color then fade-target semantics.<br>If Speed is non-zero, LEDs fade to target color.<br>**Any other payload length is ignored**: nothing is rendered, the button LEDs are not switched to host-controlled mode, a running host timeout is not restarted, and there is no response. Firmware up to v1.6.2-beta.1 rendered every other length from 26 up as the 25-byte layout (24 color bytes, Speed from payload byte 24), so a host sending a layout the firmware did not know showed garbage colors. |
| `0x15` | `LED_BILLBOARD` | 24 bytes | Compatibility no-op. The payload is validated and discarded because this board has no rendered billboard output. |
| `0x16` | `LED_PWM` | 3 bytes | Control PWM channels (FETs).<br>**Payload**: `[BodyLed, ExtLed, SideLed]` (0-255). |
| `0x2A` | `LED_MODE` | None or 1 byte | Query or set the local button LED mode.<br>**Payload**: omitted = query, `[mode]` = set mode.<br>**Response**: `FF 2A 09 [ok] [mode] [host_active] [idle_effect] [idle_brightness] [timeout_L] [timeout_H] [remaining_L] [remaining_H] [CS]`. |
| `0x2B` | `LED_CONFIG` | None or 4 bytes | Query or set the local idle effect configuration.<br>**Payload**: omitted = query, or `[idle_effect] [idle_brightness] [timeout_L] [timeout_H]`.<br>**Response**: `FF 2B 09 [ok] [mode] [host_active] [idle_effect] [idle_brightness] [timeout_L] [timeout_H] [remaining_L] [remaining_H] [CS]`. |

**Notes:**
- **RGB Data**: 3 bytes per LED in R, G, B order.
- **Speed**: 0 = Immediate, >0 = Fade duration (lower is slower, calculation: `4095 / speed * 8` ticks).
- **Button LED state machine**: boot uses a local startup sweep, idle currently keeps button LEDs off, and any accepted `LED_BUTTON` command (see its payload lengths above) or UART LED board GS command switches the button LEDs to host-controlled mode.
- **Mode values**: `0` = auto/default local mode, `1` = host controlled, `2` = off, `3` = boot effect, `4` = idle effect only, `5` = input reactive, `6` = diagnostic compatibility value, `7` = error compatibility value.
- **Default local mode**: boot completion, host timeout, and `LED_MODE` value `0` enter input-reactive idle mode.
- **Mode priority**: host control holds the last host frame, off stays off, and local modes render boot/input-reactive/idle behavior without diagnostic or error override.
- **Boot effect**: smooth blue-white sweep across the 8 logical button LED groups for about `1600 ms`, then returns to idle.
- **Input reactive**: button groups are off at rest and show cyan-white highlight while pressed.
- **Diagnostic**: currently disabled; mode value `6` is accepted for compatibility and returns to the default local mode.
- **Error**: currently disabled; recent capsense UART/link errors no longer force a red button LED effect, and mode value `7` returns to the default local mode.
- **Idle effects**: currently disabled; `IDLE` keeps button LEDs off.
- **Host timeout**: default is `0 ms`, so host-controlled lighting holds the last frame until explicitly released. Setting a non-zero timeout with `LED_CONFIG` enables automatic return to the default local mode after that many milliseconds without another host LED command. An accepted `LED_CONFIG` write while the LEDs are host controlled restarts the timeout from the moment of the write (a timeout of `0` disables it), also when the value is unchanged; in any other mode the write only stores the value and the next host LED command starts the timeout.

### Touch & Settings Commands

Configure touch sensor parameters and read raw data.

| Cmd  | Name | Payload | Response | Description |
|:-----|:-----|:--------|:---------|:------------|
| `0x03` | `SCAN_START` | None | None | Compatibility no-op; capsense scanning is always active. |
| `0x04` | `SCAN_STOP` | None | None | Compatibility no-op; capsense scanning is always active. |
| `0x05` | `READ_MONO_THRESHOLD` | 1 byte (`idx`) | `FF 05 03 [idx] [val_L] [val_H] [CS]` | Read threshold for sensor `idx` (0-33). |
| `0x06` | `WRITE_MONO_THRESHOLD` | 3 bytes (`idx`, `val_L`, `val_H`) | `FF 06 01 01 [CS]` | Write threshold for sensor `idx`. |
| `0x07` | `READ_TOUCH_SHEET` | None | `FF 07 22 [34 bytes] [CS]` | Read the 34-entry logical-to-physical touch mapping table. |
| `0x08` | `WRITE_TOUCH_SHEET` | 34 bytes | `FF 08 01 01 [CS]` | Write the logical-to-physical mapping. The payload must be a permutation of `0..33`; duplicate or missing physical channels are rejected. |
| `0x09` | `TO_DEBUG_MODE` | Optional 1 byte (`mode`) | `FF 09 01 [ok] [CS]` | Enable VOFA/debug streaming. Omitting `mode` keeps the legacy single-channel focus stream. `mode=0` selects the legacy focus stream, while `mode=1` selects RAW JustFloat streaming for all 34 `Touch.channel_raw[]` values at once. **Refused during a game session** (`ok=0`, nothing changes), see [Debug mode and game sessions](#debug-mode-and-game-sessions). |
| `0x0A` | `SET_DEBUG_CHANNEL` | 1 byte (`channel`) | `FF 0A 02 [channel] [ok] [CS]` | Select the logical touch channel (0-33) used by the legacy single-channel VOFA/debug stream. |
| `0x0B` | `EXIT_DEBUG_MODE` | None | `FF 0B 01 01 [CS]` | Exit VOFA/debug streaming and return to the normal runtime/report path without rebooting the board. A game session starting also ends debug mode, without this reply. When debug mode is already off it only replies: the button LEDs keep their mode. |
| `0x12` | `READ_DELAY_SETTING` | 1 byte (`idx`) | `FF 12 02 [idx] [val] [CS]` | Read delay setting `idx` (0-1). |
| `0x13` | `WRITE_DELAY_SETTING` | 2 bytes (`idx`, `val`) | `FF 13 01 [idx] [CS]` | Write delay setting `idx`. |

Commands `0x17` and `0x1C`-`0x20` belonged to the removed on-device calibration
subsystem and are not accepted by the current firmware. Use the raw-34 debug
stream plus `WRITE_MONO_THRESHOLD` / `WRITE_TOUCH_SHEET` from host tooling.

#### Debug mode and game sessions

Debug mode stops what a game reads: `mode=1` (RAW_34) stops the Custom HID
button/touch report (MI_01) the IO DLLs play on, every debug mode silences the
CDC live stream, and the button LEDs drop host control for the local mode.
`TO_DEBUG_MODE` is therefore refused (`FF 09 01 00 [CS]`, no state change) while
a game session uses the controller:

- a `HEART_BEAT` from any transport arrived within the last 300 ms (an IO DLL is
  loaded), or
- touch scan is on (`{STAT}`) and a program collected CDC IN within the last
  500 ms (a game opened the COM port itself and reads its touch there). Touch
  scan alone does not count, because it stays on after the game exits. A
  `TO_DEBUG_MODE` that came in on the COM port is exempt from this second rule:
  Windows opens a COM port exclusively, so its sender is the one reading it.

So the debug view works again about half a second after the game has exited.
A game session that starts while the board is in debug mode ends it with the
restore of `EXIT_DEBUG_MODE` but without its reply: any `HEART_BEAT`, or
`{RSET}`, `{HALT}` or `{STAT}` on the COM port. Firmware up to v1.6.2-beta.3
accepted `TO_DEBUG_MODE` at any time and kept debug mode until `EXIT_DEBUG_MODE`.
Hosts must treat `ok=0` as "close the game first", not as a transport error.

The host that opened debug mode is not told when a game ends it; its debug
stream just stops (the RAW_34 reports on the Custom HID, or the focus frames).
It should treat a second or so without them as "debug mode was ended". An
`EXIT_DEBUG_MODE` it sends afterwards still gets `ok=1` and changes nothing, so
it no longer takes the button LEDs from the game; up to v1.6.2-beta.3 every
`EXIT_DEBUG_MODE` reset them to the local mode.

The rule also covers the single-channel focus stream (`mode=0`) that VOFA+
reads on a free COM port: while an IO DLL heartbeats, even over Vendor HID
only, `TO_DEBUG_MODE` is refused and a heartbeat ends focus mode. Close the IO
DLL to tune thresholds live.

The focus stream sends one VOFA+ JustFloat frame per millisecond on CDC IN: six
little-endian floats (raw count, enter line, release line, hold state, touched,
hold duration of the selected channel) and the tail `00 00 80 7F`, as one
packet. Over the COM port the acks of `TO_DEBUG_MODE` and `SET_DEBUG_CHANNEL`
arrive in the same byte stream, always between two whole frames, so VOFA+ sees
at most a few bytes of junk before the next frame. Up to v1.6.2-beta.3 a frame
went out as two packets, floats then tail, at twice the rate the CDC endpoint
is served: once the queue was full the floats kept going out and the tails were
dropped (seen in the host model, not on a board). The acks went to Vendor HID
then; answered on the COM port, they could also have split a frame.

### System Commands

System management and information.

| Cmd  | Name | Payload | Response | Description |
|:-----|:-----|:--------|:---------|:------------|
| `0x10` | `RESET` | None | `FF 10 01 01 [CS]` | Software reset (MCU reboot) once the ack has left, see [Reset timing](#reset-timing). |
| `0x11` | `HEART_BEAT` | None | None | Compatibility keepalive. Refreshes the 300 ms host-active window: while it is open the normal key mapping of the keyboard HID is suppressed (only `Enter` for card scan passes, see [Keyboard HID](usb-endpoints.md#keyboard-hid)) and `TO_DEBUG_MODE` is refused; it also ends debug mode. Only a heartbeat sent **on the COM port** refreshes the window that makes CDC carry periodic `AUTO_SCAN` reports (unless touch scan is enabled, `{STAT}`); one over Vendor HID leaves the COM port alone (see Device Reports below). |
| `0x1A` | `GET_CONTROLLER_ROLE` | None | `FF 1A 03 [role] [pid_L] [pid_H] [CS]` | Read the persisted controller role. `role=1` means 1P, `role=2` means 2P. The returned PID matches the active USB identity. |
| `0x1B` | `SET_CONTROLLER_ROLE` | 1 byte (`role`) | `FF 1B 02 [role] [ok] [CS]` | Set controller role to 1P (`1`) or 2P (`2`). On success the role is saved to Flash and the MCU reboots, once the ack has left, so USB re-enumerates with the matching PID. The keyboard HID's ring keys follow the role: segatools' 1P keys or its 2P numpad keys; the function and Select keys are the same on both (see [Keyboard HID](usb-endpoints.md#keyboard-hid)). |
| `0x21` | `JUMP_TO_DFU` | None | `FF 21 01 01 [CS]` | Jump to System Bootloader (DFU mode) once the ack has left. |
| `0x25` | `JUMP_TO_BOOTLOADER` | None | `FF 25 01 01 [CS]` | Reboot into the Affine bootloader once the ack has left (`boot_test.py --app-jump`, the Universals Hub). |
| `0xF0` | `GET_BOARD_INFO` | None | `FF F0 [Len] [VerLen] [Ver...] [NameLen] [Name...] [UIDLen] [UID...] [CS]` | Get firmware version, board name, and MCU UID. |

**Board Info Response Format:**
- `Version Length` (1 byte) + `Version String`
- `Name Length` (1 byte) + `Name String` (e.g., "1020-050201")
- `UID Length` (1 byte) + `UID Bytes` (12 bytes)

#### Reset timing

`RESET`, `SET_CONTROLLER_ROLE` (on success), `JUMP_TO_DFU` and
`JUMP_TO_BOOTLOADER` queue their ack on the transport the command came in on and
hold the reset until it has left: nothing of it still queued, and the IN
transfer that carried it completed (or given up by the 50 ms in-flight watchdog,
when the host does not collect it; the packet stays armed, so a late poll may
still read it). Then the host gets 50 ms to read the ack out of
its driver: a completed transfer has only reached the driver, and a report the
program has not read yet is lost when the device drops off the bus. The whole
wait ends no later than 100 ms (`0x10`, `0x1B`) or 200 ms (`0x21`, `0x25`) after
the command, the fixed delay these commands used before. With a host that
collects the ack at once the board resets about 52 ms after the command.
Firmware up to v1.6.2-beta.3 always waited the full fixed delay, whether the ack
had left or not.

### Diagnostics Commands

| Cmd  | Name | Payload | Response | Description |
|:-----|:-----|:--------|:---------|:------------|
| `0x18` | `GET_CAPSENSE_UART_STATS` | Empty or `01` | `FF 18 23 [...] [CS]` | Read PSoC/capsense UART parser counters. Payload `01` resets counters before reading. |
| `0x19` | `GET_USB_CDC_STATS` | Empty or `01` | `FF 19 38 [...] [CS]` | Read CDC TX queue and retry counters. Payload `01` resets counters before reading. |
| `0x26` | `GET_CAPSENSE_DEBUG_STATS` | Empty or `01` | `FF 26 14 [...] [CS]` | Read debug stream enqueue counters. Payload `01` resets counters before reading. |
| `0x28` | `GET_LIVE_STATE` | None | `FF 28 0A [Btn0_L] [Btn0_H] [Btn1] [Touch0..6] [CS]` | Read the buttons and the touch bits once, in the layout of the [Auto Scan Report](#auto-scan-report-0x01); the button bits are in [Button Bytes](#button-bytes). A request with a payload is ignored. Not to be confused with the Touch Scan Frame, whose start byte is also `0x28`. |
| `0x29` | `GET_TOUCH_HID_STATS` | Empty or `01` | `FF 29 30 [...] [CS]` | Read dedicated Touch HID frame/part/drop counters. Payload `01` resets counters before reading. See [Touch HID Protocol](touch-hid-protocol.md). |
| `0x2C` | `GET_RECOVERY_STATS` | None | `FF 2C 39 [57 bytes] [CS]` | Read-only. Reset-guard fault record plus the capsense, WS2812 and USB in-flight-watchdog recovery counters and the button re-closure counters. There is no reset form: a request with any payload is ignored without a reply. See [GET_RECOVERY_STATS (0x2C)](#get_recovery_stats-0x2c). |
| `0x2D` | `TOUCH_TRACE` | 2 bytes (`op`, `period`) | None | Touch trace lease, **Vendor HID only**, never replies. `op=1` starts or refreshes the lease, `op=2` does the same and asks for a sync point (a host that starts reading), `op=0` stops it. `period` asks for a checkpoint every `period` recorded frames (`0` = only at sync points). While leased, MI_05 carries mode-2 trace reports next to the unchanged touch stream. See [TOUCH_TRACE (0x2D)](#touch_trace-0x2d). |

#### GET_RECOVERY_STATS (0x2C)

Request: `FF 2C 00 2B`. Reply: `FF 2C 39 [57-byte payload] [CS]`, 61 bytes, sent
like the other stats replies as one Vendor HID report, or as one CDC packet when
the request came in on the COM port. Offsets below are payload offsets (frame
offset = payload offset + 3).

| Offset | Type | Field |
|:---|:---|:---|
| 0 | u8 | `layout_version`, currently `1` |
| 1 | u8 | `last_reset_cause` (table below) |
| 2 | u8 | `last_fault_reason` (table below); `0` if the last reset was not a recorded fault |
| 3 | u8 | `consecutive_unhealthy`: watchdog/fault resets in a row, including the one that caused this boot |
| 4 | u8 | `flags`: bit 0 = watchdog running, bit 1 = safe mode (watchdog not started this boot); bits 2-7 are 0 |
| 5 | u32 | `last_fault_pc` |
| 9 | u32 | `last_fault_lr` |
| 13 | u32 | capsense `ambiguous_frame_count` |
| 17 | u32 | WS2812 `dma_error_count` |
| 21 | u32 | WS2812 `recovery_count` (includes timeout recoveries) |
| 25 | u32 | WS2812 `timeout_recovery_count` |
| 29 | u32 | USB `cdc_abort_count` |
| 33 | u32 | USB `custom_abort_count` |
| 37 | u32 | USB `vendor_abort_count` |
| 41 | u32 | USB `keyboard_abort_count` |
| 45 | u32 | USB `touch_abort_count` |
| 49 | u32 | Button `reclosure_swallowed_count`: re-closures dropped (firmware after v1.7.1-beta.2) |
| 53 | u32 | Button `reclosure_delayed_count`: re-closures reported after the 18 ms hold (firmware after v1.7.1-beta.2) |

**Versioning rule:** the frame grows by appending fields only; existing offsets
never move. Hosts key on `layout_version`, read the fields they know, take the
payload size from `Len` and ignore trailing bytes. The payload cannot exceed 60
bytes because the reply must fit one 64-byte Vendor HID report or CDC packet.

The Affine bootloader clears the MCU reset flags before it starts the
application, so on a board the cause is derived from the retained reset-guard
record and is only ever `0`, `4` or `5`. Values `1`, `2` and `3` need reset
flags that reach the application, for example a start from a debugger without
the bootloader.

| `last_reset_cause` | Name | Meaning |
|:---|:---|:---|
| `0` | `OTHER` | Neither a watchdog reset nor a recorded fault. Behind the bootloader this is every clean boot: power-on, NRST while the watchdog is not running, and every intentional reset (RESET, role change, DFU/bootloader entry) |
| `1` | `POWER_ON` | Power-on / brown-out reset. Only with reset flags present |
| `2` | `PIN` | NRST pin only. Only with reset flags present |
| `3` | `SOFTWARE` | Intentional `NVIC_SystemReset()`. Only with reset flags present |
| `4` | `WATCHDOG` | The watchdog was running and the reset was not announced as intentional: a hung task, but also an NRST press or a power dip that SRAM survives while the watchdog runs (counted as a watchdog reset on purpose). With reset flags present: independent or window watchdog flag |
| `5` | `FAULT` | Reset with a recorded fault reason |

| `last_fault_reason` | Name | `last_fault_pc` / `last_fault_lr` |
|:---|:---|:---|
| `0` | `NONE` | 0 / 0 |
| `1` | `HARDFAULT` | Stacked PC / stacked LR. If the exception frame pointer was not usable: 0 / `EXC_RETURN` |
| `2` | `MEMMANAGE` | Same as `1` |
| `3` | `BUSFAULT` | Same as `1` |
| `4` | `USAGEFAULT` | Same as `1` |
| `5` | `NMI` | 0 / 0 |
| `6` | `ERROR_HANDLER` | Return address of the `Error_Handler()` call / 0 |
| `7` | `ASSERT` | Return address of the failed `configASSERT` / 0 |
| `8` | `STACK_OVERFLOW` | TCB address of the task / first four task-name characters |
| `9` | `MALLOC_FAILED` | Return address of the hook call, inside `pvPortMalloc` / 0 |
| `10` | `UNKNOWN` | A fault path passed an invalid reason |

The values come from `Core/Inc/reset_guard.h`. `GET_RECOVERY_STATS` itself clears
nothing, but three of its counters are cleared by the reset forms of older
commands: `ambiguous_frame_count` by `0x18` with payload `01`, `cdc_abort_count`
by `0x19 01`, `touch_abort_count` by `0x29 01`. The reset-guard fields and the
other counters hold until the next reset. Mechanisms and expected values:
[Runtime recovery](runtime-recovery.md).

#### TOUCH_TRACE (0x2D)

`FF 2D 02 01 40 6F` (refresh, period 64), `FF 2D 02 02 40 70` (refresh and
resync), `FF 2D 02 00 00 2E` (stop). The lease lasts 3 s after the last `op=1`
or `op=2`, so a holder sends `op=1` every second; an expired lease starts again
with the next one. All holders share the lease, and the smallest non-zero
period among those refreshing within 3 s applies. The command is ignored on the
COM port, with a payload shorter than 2 bytes and for any other `op`. It sends
no reply (support shows as a STATUS report on MI_05 at once) and changes nothing
else: no heartbeat, debug mode, touch scan flag, LED mode or queue. Firmware
before the trace ignores `0x2D` like any unknown command. Reports, rules and
timing: [Touch Trace](touch-trace.md).

---

## Device Reports (Device -> Host)

The device sends touch/status data to the host automatically over CDC based on state.

CDC IN carries one live stream at a time, at most one frame every 2 ms:

| `Touch Scan Flag` (`{STAT}`) | Heartbeat on the COM port active | CDC live stream |
|:---|:---|:---|
| enabled | no | Touch Scan Frame |
| enabled | yes | Touch Scan Frame |
| not enabled | yes | Auto Scan Report |
| not enabled | no | none |

A heartbeat over Vendor HID does not appear in this table: it never changes
what the COM port carries.

`{STAT}` decides because it names the reader of the COM port: a game that opened
the port itself parses Touch Scan Frames and nothing else. A heartbeat names that
reader only when it comes in on the port itself; the Rust IO DLL sends it over
Vendor HID without ever opening the port. Two earlier behaviours fed a game Auto
Scan Reports it cannot parse:

- From v1.3.0 (Vendor HID as a command transport) on, a heartbeat from any
  transport switched the port to Auto Scan Reports even with touch scan enabled;
  the game lost touch for as long as the heartbeats kept coming. Fixed in
  v1.6.2-beta.3.
- Up to v1.6.2-beta.3, a heartbeat from any transport still selected Auto Scan
  Reports while touch scan was off. A game that holds the port open next to the
  Rust IO DLL (buttons and LEDs from the DLL, touch from the port) got binary
  frames every 2 ms through its whole `{RSET}` / `{HALT}` / ratio / sensitivity
  handshake before `{STAT}`, and again after every `{HALT}`.

IO DLLs that read Auto Scan Reports from the COM port send heartbeats on that
port and never `{STAT}`, so nothing changes for them. The 300 ms window the
firmware opens at start-up as if a heartbeat had come (keys suppressed) no
longer starts Auto Scan Reports either.

The flag stays set until `{HALT}`, `{RSET}`, any `{L...}` / `{R...}` command, a
`HEART_BEAT` received **on the COM port**, or a reset; closing the COM port does
not clear it. The COM-port heartbeat is what lets an IO DLL that reads Auto Scan
Reports take the port over after a game that never sent `{HALT}`: whoever
heartbeats on the port owns it and reads binary frames. A heartbeat over Vendor
HID leaves the flag alone.

Both streams are off in debug mode and during a benchmark quiet period.

### Auto Scan Report (0x01)
Sent periodically while a heartbeat on the COM port is active (`HEART_BEAT`
received on CDC OUT within the last 300 ms) and the `Touch Scan Flag` is not
enabled.

**Frame Size**: 14 bytes
**Format**:
`FF 01 0A [Btn0_L] [Btn0_H] [Btn1] [Touch0] ... [Touch6] [CS]`

- **Btn0_L**: `button_status[0] & 0x0F` (ring buttons 1-4)
- **Btn0_H**: `button_status[0] & 0xF0` (ring buttons 5-8)
- **Btn1**: `button_status[1]`, the function buttons (see [Button Bytes](#button-bytes))
- **Touch0..6**: 7 bytes containing 34 touch sensor bits (packed 5 bits per byte).

`GET_LIVE_STATE` (`0x28`) answers with the same frame once, `0x28` in place of
`0x01`.

### Button Bytes

Three reports carry the raw buttons, all as the same two bytes read from the
pins (`Core/Src/button.c`): bytes 0 and 1 of the Custom HID input report (MI_01;
buffer offsets 1 and 2 in a Windows read, behind the report ID byte), and
`Btn0_L`/`Btn0_H` plus `Btn1` (frame bytes 3 to 5) of the Auto Scan Report and
the `GET_LIVE_STATE` reply. A bit is 1 while its button is held.

Byte 0 (`button_bits[0]`): bit n is ring button n + 1, on `PA0` to `PA7`.

Byte 1 (`button_bits[1]`), the function buttons:

| Bit | Mask | Pin | Button | Keyboard HID key (direct mode) | An IO DLL reports it as |
|:--|:--|:--|:--|:--|:--|
| 0 | `0x01` | `PC4` | Test | `F1` | `opbtn` TEST `0x01` |
| 1 | `0x02` | `PB0` | Service | `F2` | `opbtn` SERVICE `0x02` |
| 2 | `0x04` | `PB1` | Coin | `F3` | `opbtn` COIN `0x04` |
| 3 | `0x08` | `PB2` | Card scan | `Enter`, also while an IO DLL heartbeats | nothing, see below |
| 4 | `0x10` | `PB10` | 1P SELECT | `3` | player 1 `gamebtn` SELECT `0x100` |
| 5 | `0x20` | `PB11` | 2P SELECT | Keypad `*` | player 2 `gamebtn` SELECT `0x100` |
| 6-7 | | | always 0 | | |

`opbtn` and `gamebtn` are segatools' `mai2io` API (`games/mai2io/mai2io.h`);
the keys are its defaults, see [Keyboard HID](usb-endpoints.md#keyboard-hid).

- Test, service and coin exist once per cabinet: an IO DLL takes them from
  either board.
- The pin decides the player, not the board's controller role: bit 4 from any
  board is player 1's Select, bit 5 from any board player 2's. With the
  standard wiring the 1P board has its Select on `PB10` and the 2P board on
  `PB11`; a board wired with both gives each player their Select.
- IO DLLs must not decode bit 3. The keyboard HID sends `Enter` for it even
  during an IO DLL session, and segatools' `aimeio` scans the card on that key
  (`[aime] scan`); a DLL that decodes the bit as well adds a second input to
  every scan.

!!! warning "Host software that decodes byte 1 differently"
    IO DLLs from Af_mai `6a4d43b` (2025-12-20) through the Rust Affine_IO
    `v1.2.0-rc.1` decode byte 1 shifted by one: bit 0 Select, bit 1 Test,
    bit 2 Service, bit 3 Coin, bits 4 and 5 ignored. With them Test acts as
    Select, Service as Test, Coin as Service, a card scan also inserts a coin,
    and the Select buttons do nothing. No Rust Affine_IO release decodes the
    layout above yet: the fix is unreleased, on its branch
    `fix/mai2-function-buttons`.

    CurvaMods `0.1.3` reads the Custom HID itself and adds what it reads to the
    game's input. It uses the same shifted order, Select from each player's own
    board only. Next to anything that reads byte 1 as above (the keyboard HID
    in direct mode, or a fixed IO DLL) Test, Service and Coin then each give
    two inputs: Test also presses that board's player's Select, Service also
    Test, Coin also Service. CurvaMods has to be fixed in the same release as
    the Rust Affine_IO.

    The firmware has sent the layout above since the first G431 firmware
    (`992fe72`), and the IO DLL paired with it, the C Affine_IO `v0.1.x`,
    decodes it that way with two differences:

    - It reads bit 4 only from the 1P board and bit 5 only from the 2P board
      (told apart by USB PID). With the standard wiring the result is the same;
      a Select wired to the other board's pin does nothing.
    - It passes Coin on as a level. segatools counts one coin on every poll that
      reports Coin, so one press gives several credits. The Rust Affine_IO and
      segatools' own `mai2io` report Coin for one poll per press.

### Touch Scan Frame (0x28)
Sent periodically while the `Touch Scan Flag` is enabled (via `{STAT}`), with or
without a heartbeat.

**Frame Size**: 9 bytes
**Format**:
`28 [Touch0] ... [Touch6] 29`

- **Start**: `0x28` (`(`)
- **Touch Data**: 7 bytes (same packing as Auto Scan)
- **End**: `0x29` (`)`)

### Vendor HID Command Notes

The Vendor HID Command interface is the preferred transport for commands and
responses. It answers only the commands that came in on it; a command written
to the COM port is answered on the COM port. `TOUCH_TRACE` (`0x2D`) is accepted
on this interface only and never answered.

- Usage page: `0xFFCA`
- Usage: `0x0002`
- OUT report: 64-byte command input
- IN report: 64-byte command response
- Windows HID report buffers: 65 bytes with a leading report ID byte

Each command response uses the same binary frame format as CDC-era responses. A
host should parse the first valid `0xFF` frame and ignore trailing zero padding.

### Custom HID Notes

The normal 24-byte Custom HID input report is laid out as follows:

- bytes `0..1`: button bitmap, ring buttons then function buttons (see
  [Button Bytes](#button-bytes))
- bytes `2..3`: little-endian sequence number
- bytes `4..8`: 34-channel touch bitmap
- bytes `9..23`: reserved

The interface also remains available for benchmark reports. Controller role is distinguished by USB PID:

- `0x52A5`: Controller 1P
- `0x52A6`: Controller 2P

---

## Legacy ASCII Protocol (0x7B)

These commands start with `{` (`0x7B`) and are 6 bytes long. They are primarily for compatibility with Aime-compatible readers/tools.

| Command | Description | Response |
|:--------|:------------|:---------|
| `{STAT}` | Enable Touch Scan reporting (sets `touch_scan_flag = 1`). Also ends debug mode. | None |
| `{HALT}` | Legacy compatibility command. Sets `touch_scan_flag = 0`. Also ends debug mode. | None |
| `{RSET}` | Clears the `Touch Scan Flag`. Also ends debug mode. | None |
| `{R...}` | Player 2 commands (e.g., `{Rrat}`, `{Rsen}`).<br>Currently placeholders, echoes command. | `(R...)` |
| `{L...}` | Player 1 commands (e.g., `{Lrat}`, `{Lsen}`).<br>Currently placeholders, echoes command. | `(L...)` |

**Note**: The `{R...}` and `{L...}` commands are intended for setting Ratio and Sensitivity but are currently not fully implemented (they update the `player` variable but do not apply settings).

---

## LED Controller Protocol (UART)

In addition to the USB command protocol, the firmware implements a dedicated LED control protocol on the UART interface (typically for internal communication or specific LED controllers).

### Frame Format

| Offset | Field | Size | Description |
|:---|:---|:---|:---|
| 0 | Sync | 1 | `0xE0` |
| 1 | DstNodeID | 1 | Destination Node ID |
| 2 | SrcNodeID | 1 | Source Node ID |
| 3 | Length | 1 | Length of Payload (Cmd + Data) |
| 4 | Cmd | 1 | Command ID |
| 5 | Data | Var | Command Data |
| 5+N | Checksum | 1 | Sum of bytes `DstNodeID` to end of `Data` |

**Escaping**:
If any byte in the frame (except Sync) is `0xE0` or `0xD0`, it is escaped:
- `0xE0` -> `0xD0 0xDF`
- `0xD0` -> `0xD0 0xCF`

**Resync**: an unescaped `0xE0` inside a partly received frame starts a new frame;
the partial frame is dropped without a reply. This also applies right after an
escape byte (`0xD0 0xE0` is malformed) and at the checksum position, so a
truncated frame no longer costs the next valid command.

### Commands

| Cmd | Name | Payload | Description |
|:---|:---|:---|:---|
| `0x10`, `0x7D`, `0x7E`, `0x3B` | Compatibility initialization commands | None | Acknowledge success, matching firmware before v1.6.1. These are no-ops: no MCU reset, response suppression, or dot-correction update. |
| `0x11` | `SetTimeout` | Any (nominally `[Timeout]`) | Acknowledged no-op for any Length of at least 1 (status Ok, empty reply). The payload is ignored and not echoed. |
| `0x3F` | `SetDc` | `[Start] [End] [Skip] [Dc0] [Dc1] [Dc2]` | Acknowledged no-op. No dot-correction update. |
| `0x82` | `SetLedDirect` | Any (nominally 33 bytes, 11 x RGB) | Acknowledged no-op for any Length of at least 1. Renders nothing. |
| `0xFD` | `SetBootMode` | Any | Acknowledged no-op for any Length of at least 1. Never enters a bootloader or resets; the board keeps answering. |
| `0x31` | `SetLedGs8Bit` | `[Idx] [R] [G] [B]` | Set LED `Idx` to color immediately. |
| `0x32` | `SetLedGs8BitMulti` | `[Start] [Count] [Skip] [R] [G] [B] [Speed]` | Set a range of LEDs to the same color immediately. `Skip` and `Speed` are ignored, and `Speed` may be omitted (Length 7); the real game sends it (Length 8).<br>`Count` `0x20` means all LEDs; the range is clamped to the 8 button LEDs, and `Start` of 8 or more returns `ParamError`. |
| `0x33` | `SetLedGs8BitMultiFade` | `[Start] [Count] [Skip] [R] [G] [B] [Speed]` | Fade a range of LEDs to color.<br>**Speed**: `4095 / speed * 8` ticks. |
| `0x39` | `SetLedFet` | `[Body] [Ext] [Side]` | Control PWM FETs (0-255). |
| `0x3C` | `SetLedGsUpdate` | None | Apply pending fades and refresh LEDs. |

`Length` is the payload shown plus 1 for `Cmd`. The real game sends
`SetLedGs8BitMulti` with Length 8. Firmware v1.6.1 and v1.6.2-beta.1 accepted
only Length 7 for it, so they answer the game's frame with `ParamError` and
light nothing (v1.6.0 had no Length check); both Lengths are accepted now.
`SetTimeout`, `SetLedDirect` and `SetBootMode` accept any Length from 1 to 35. A
frame with a Length above 35 is dropped without a reply. Accepted Length of
every opcode and its evidence:
[Runtime recovery](runtime-recovery.md#accepted-length-per-opcode-after-beta1).

`SetLedGs8Bit`, `SetLedGs8BitMulti`, `SetLedGs8BitMultiFade`, and
`SetLedGsUpdate` enter the button LED `host controlled` state. Read-only board
information and EEPROM commands do not change the local button LED state.

WS2812 DMA errors and missing completions are recovered by the LED task. An
in-flight transfer older than 10 ms is stopped before its DMA buffer is rebuilt;
the latest requested colors are retransmitted. The error ISR only records the
fault. Unknown UART commands still return `CommandUnknown`, and recognized
commands with a Length outside their accepted range return `ParamError`
without rendering or taking host control.
