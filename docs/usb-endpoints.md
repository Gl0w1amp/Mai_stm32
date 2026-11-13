# USB Endpoint Layout

The firmware enumerates as one USB composite device. Endpoint `0` is the
standard USB control endpoint used for enumeration, descriptors, and class setup
requests. The application-facing interfaces use eight additional endpoint
addresses.

Endpoint numbers are directional. For example, `0x81 IN` and `0x01 OUT` both use
endpoint number `1`, but they are separate USB directions and serve different
functions.

## Enabled Interfaces

- CDC ACM virtual COM port
- Keyboard HID
- Custom HID button/debug input collection
- Vendor HID command collection
- Touch HID real-time touch stream

Mouse, audio, MSC, DFU, and printer classes are disabled in this firmware.

## Endpoint Table

| Endpoint | Direction | Interface | Transfer | Packet/report size | Purpose |
|:--|:--|:--|:--|:--|:--|
| `0x00` / `0x80` | OUT / IN | Control EP0 | Control | 64 bytes | USB enumeration, descriptors, and class control requests |
| `0x81` | IN | Keyboard HID | Interrupt | 14-byte report | Keyboard/button emulation reports, ring keys per controller role (see [Keyboard HID](#keyboard-hid)) |
| `0x82` | IN | Custom HID | Interrupt | 24-byte firmware payload, 25-byte host input report | Button bitmap (per bit in [Button Bytes](communication-commands.md#button-bytes)), sequence, piggybacked 34-channel touch bitmap, and benchmark reports; usage page `0xFFCA`, usage `0x0001` |
| `0x83` | IN | Vendor HID Command | Interrupt | 64-byte firmware report, 65-byte Windows HID report | Responses to commands received on `0x01`, usage page `0xFFCA`, usage `0x0002` |
| `0x01` | OUT | Vendor HID Command | Interrupt | 64-byte firmware report, 65-byte Windows HID report | Host command input, usage page `0xFFCA`, usage `0x0002` |
| `0x84` | IN | CDC ACM Data | Bulk | 64 bytes | Live touch stream, legacy ASCII echoes, and responses to commands received on `0x02` |
| `0x02` | OUT | CDC ACM Data | Bulk | 16 bytes | Compatibility command ingress, legacy ASCII commands and app-jump requests |
| `0x85` | IN | CDC ACM Notification | Interrupt | 8 bytes | CDC serial-state/control notifications |
| `0x86` | IN | Touch HID | Interrupt | 64-byte report | Real-time touch strength stream (mode 1) and, while a host holds a trace lease, the [touch trace](touch-trace.md) (mode 2); usage page `0xFF00`, usage `0x0031` |

## Transport Rules

New host tools should send commands through the Vendor HID Command interface and
read responses from Vendor HID IN. The command frame format is identical to the
legacy CDC command frame format, but Windows HID APIs expose a leading report-ID
byte. With the current descriptor the report ID is `0`, so host buffers are
typically 65 bytes and the firmware command frame starts at host buffer offset
`1`.

A command is answered on the transport it came in on. A command written to
Vendor HID OUT gets its response on Vendor HID IN. A command written to the COM
port (CDC OUT) gets it on the COM port (CDC IN): one packet that holds exactly
the frame, with no padding, between two whole live-stream frames. Firmware
v1.3.0 up to v1.6.2-beta.3 sent every response to Vendor HID IN, so the hosts
that write to the COM port and read the answer there got none:
`boot_test.py --app-jump` (the `0x25` ack), the AffineLab C IO DLL's board-info
request, the old C configuration tool and `scripts/touch_hid_monitor.py --cdc`.
No known host writes to the COM port and reads the response on Vendor HID.

Frames that are not the response to one command keep their routes: the legacy
ASCII echoes `(....)` always go to the COM port, the `BENCHMARK_EVENT` (`0x23`)
event to CDC IN, and the `BENCHMARK_HID_EVENT` (`0x24`) event to the Custom HID.

CDC IN otherwise carries the live stream (see
[Device Reports](communication-commands.md#device-reports-device-host)): Touch
Scan frames after `{STAT}`, or `AUTO_SCAN` frames for a host that sends
`HEART_BEAT` on the COM port. A heartbeat over Vendor HID never selects
`AUTO_SCAN`: the Rust IO DLL sends it there and never opens the COM port, while
a game may hold that port open.

The Touch HID endpoint (`0x86`) carries a mode-1 frame every 5 frames: part 0
when the window opens, part 1 in the next pass, 400 reports per second. While a
host holds a touch trace lease (`0x2D`), trace reports (mode 2) take the idle
slots of that window, submitted after every other IN transfer of the pass: with
SOF-placed passes (see [Pass Timing](#pass-timing)) slots 2, 3 and 4 whenever
one is waiting, 600 reports per second; with 1 ms passes slot 2, and slot 3
when three or more are waiting. At a PSoC's ~317 frames per second the trace
takes about 360 reports per second ([Touch Trace](touch-trace.md)). A host that
polls the endpoint every frame sees the mode-1 reports at the same moments as
without the lease. One that skips the poll right after a slot-4 report delays
the next part 0 by a frame; the trace's STATUS report counts that
(`mode1_deferred_total`). Without a lease the endpoint sends mode 1 only, as
before. Readers must dispatch on the report's mode byte (see
[Touch HID Protocol](touch-hid-protocol.md)).

`RESET` (`0x10`), `SET_CONTROLLER_ROLE` (`0x1B`), `JUMP_TO_DFU` (`0x21`) and
`JUMP_TO_BOOTLOADER` (`0x25`) reset once their ack has left on its transport (IN
completion seen) plus 50 ms for the host program to read it from its driver.
The wait ends no later than the fixed delay these commands used before: 100 ms
for `0x10` and `0x1B`, 200 ms for `0x21` and `0x25`, measured from the command.
An ack the host never collects (COM port closed) costs no more than that.

## Button Re-closure Filter

`button_scan` reads the pins every 3 ms and filters each of the 8 ring keys and
6 function pins on its own, before anything reaches the keyboard HID or the
Custom HID button bitmap:

- A closure more than 21 ms after the last opening is a press and is reported on
  the scan that sees it.
- A closure within 21 ms of the last opening is reported only after it has stayed
  closed for 18 ms. If it opens first it is dropped, and that opening restarts
  the 21 ms.
- A release is reported on the scan that sees it, so hold-note releases do not
  move.

The limits come from 7,184 closures in 18 played sessions: closures in that band
last 9-12 ms at the median and mostly at most 18 ms, and few come more than 21 ms
after an opening. Replaying those closures through `button.c` drops 1,926 and
delays 59 by 18 ms. A deliberate re-press inside the 21 ms comes out 18 ms late,
and one that stays closed for 18 ms or less is lost. A press whose contact
first blips for a few ms is delayed too: in 6 of those closures the blip was reported and the
real press came 18 ms late.

`GET_RECOVERY_STATS` (`0x2C`) counts both outcomes. Host tools now see filtered
bits on `0x82`, so a capture no longer shows the rebounds the filter dropped. SIM
images generate their button presses after the filter.

## Keyboard HID

In direct mode (the game runs segatools' built-in `mai2io`/`aimeio`, no IO DLL)
the keyboard HID is the only path for the buttons, the operator keys and card
scan. The 14-byte report has one slot per button: the key's HID usage while the
button is held, `0` otherwise. The keys are segatools' defaults, so
`segatools.ini` needs no `[button]` section. The ring keys follow the controller
role, the one that picked the USB PID (`0x52A5` 1P, `0x52A6` 2P). The role is
set at boot and changes only through `SET_CONTROLLER_ROLE` (`0x1B`), which
reboots the board.

| Slot | Button | 1P board key | 2P board key | segatools setting |
|:--|:--|:--|:--|:--|
| 0-7 | Ring buttons 1-8 (`button_bits[0]` bits 0-7) | `W E D C X Z A Q` (usages `1A 08 07 06 1B 1D 04 14`) | Keypad `8 9 6 3 2 1 4 7` (usages `60 61 5E 5B 5A 59 5C 5F`) | `[button] p1Btn1`-`8` / `p2Btn1`-`8` |
| 8 | `button_bits[1]` bit 0, `PC4` Test | `F1` (`3A`) | `F1` | `[io4] test` |
| 9 | `button_bits[1]` bit 1, `PB0` Service | `F2` (`3B`) | `F2` | `[io4] service` |
| 10 | `button_bits[1]` bit 2, `PB1` Coin | `F3` (`3C`) | `F3` | `[io4] coin` |
| 11 | `button_bits[1]` bit 3, `PB2` card scan | `Enter` (`28`) | `Enter` | `[aime] scan` |
| 12 | `button_bits[1]` bit 4, `PB10` 1P SELECT | `3` (`20`) | `3` | `[button] p1Btn9` |
| 13 | `button_bits[1]` bit 5, `PB11` 2P SELECT | Keypad `*` (`55`) | Keypad `*` | `[button] p2Btn9` |

- Slots 8-13 are the same on both boards, because the pin, not the board, names
  the input (see [Button Bytes](communication-commands.md#button-bytes)). Test,
  service, coin and card scan exist only once per cabinet in segatools. `PB10`
  is player 1's Select and `PB11` player 2's on either board, so a board wired
  with both Selects gives each player theirs.
- `3` is the digit key of the main row (usage `20`, `VK` `'3'`), not Keypad `3`
  (2P ring button 4). On a PC keyboard it sits next to the 1P ring and touch
  keys, but that is only its name: it is segatools' own `p1Btn9` default, as
  keypad `*` (`VK_MULTIPLY`, `0x6A`) is for `p2Btn9`.
- segatools before `b923320` (2026-01-13) defaults `p2Btn9` to `0x54` (`T`),
  so the 2P Select needs `p2Btn9=0x6A` in `[button]` there.
- Keypad `*` does not depend on NumLock, unlike the 2P ring keys. Windows
  turns usage `55` into scan code `37` ([USB HID to PS/2 Scan Code Translation
  Table](https://download.microsoft.com/download/1/6/1/161ba512-40e2-4cc9-843a-923143f3456c/translate.pdf)),
  which the Windows SDK's `kbd.h` maps to `VK_MULTIPLY` (`T37 _EQ(MULTIPLY)`,
  for the PC/AT keyboard types and the Japanese and Korean ones alike). NumLock
  translates only the keypad digits and `.` (scan codes `47` to `53` without
  `-` and `+`), the keys the layouts flag `KBDNUMPAD`. The US layout
  flags `37` `KBDMULTIVK` instead ("numpad_* + Shift/Alt -> SnapShot"), so
  Shift or Alt held on another keyboard may turn it into Print Screen; the board
  sends no modifier keys.
- Firmware up to v1.6.2-beta.3 sent the 1P keys from a 2P board too, and `F5`
  / `F6` (`3E` / `3F`) for the Select pins, which segatools does not read. The
  1P ring keys and `F1 F2 F3 Enter` are unchanged.
- While a `HEART_BEAT` (`0x11`) hold is open (an IO DLL is running) only slot
  11, `Enter` for card scan, is sent, on both boards. The IO DLL delivers
  everything else, Select included.

!!! note "A 2P board needs NumLock on"
    Windows reports the keypad usages as `VK_NUMPAD8` and so on only while
    NumLock is on. With NumLock off the same keys arrive as Up, Page Up, Right,
    Page Down, Down, End, Left and Home, and segatools' default 2P binding sees
    no ring button; the game window gets navigation keys instead. NumLock is one
    state shared by all keyboards on the PC. Keep it on, for example as the
    logon default (`InitialKeyboardIndicators` = `2` under
    `HKEY_USERS\.DEFAULT\Control Panel\Keyboard`). The board cannot see or set
    NumLock: that needs a keyboard LED output report, and the report descriptor
    is frozen.

!!! warning "Updating from v1.6.2-beta.3 or earlier (direct mode)"
    The ring keys change only on 2P boards; both boards gain Select. For
    release notes:

    - Select works in direct mode: `PB10` sends `3` (1P Select) and `PB11`
      keypad `*` (2P Select), on either board, which segatools reads by default
      (older than `b923320`: set `p2Btn9=0x6A`, see above). Up to
      v1.6.2-beta.3 these pins sent `F5` and `F6`. A binding someone set to
      `F5` (`0x74`) or `F6` (`0x75`) by hand no longer gets a press.
    - Wire a 2P board's Select to `PB11`. `PB10` is player 1's Select on
      either board, so a 2P board wired like a 1P board now presses player 1's
      Select (so does the fixed Rust Affine_IO; the C `v0.1.x` DLL ignores it).
    - A 2P board sends the keypad keys above, which need NumLock on.
    - Delete any `[button] p2Btn1`-`p2Btn8` (or `p1Btn`) remap that was added to
      make the old keys work, for example `p2Btn1`-`8` = `0x57 0x45 0x44 0x43
      0x58 0x5A 0x41 0x51` (`W E D C X Z A Q`). It no longer matches anything
      the board sends, and every ring button is dead.
    - A board played as 1P must have role 1 (1P) in the Hub. A board left on
      role 2 and mapped to the 1P COM port now sends keypad keys, which the 1P
      binding does not read.
    - An IO DLL setup is not affected while the DLL heartbeats: the keyboard
      then sends only `Enter`, the same on both boards.

## Control Requests Addressed to an Endpoint

`GET_STATUS`, `SET_FEATURE` and `CLEAR_FEATURE(ENDPOINT_HALT)` for an endpoint
are answered by the USB core. After it clears a halt, the core queues the status
stage and then passes the request on to the classes. No class here has anything
to do on a halt clear, so the request completes normally. Class or vendor
requests addressed to an endpoint are STALLed (Request Error), because no
interface defines one.

A class request to the CDC interface with a host-to-device data stage longer
than 7 bytes is a Request Error. The data stage is received into the class's
512-byte `hcdc->data[]`, and the only such request the CDC uses is the 7-byte
`SET_LINE_CODING`. Up to `v1.7.1` the host's `wLength` was armed unchecked, so
a longer one was received past the array.

A standard request for an endpoint the device does not have is a Request Error
too (USB 2.0 9.4): the core answers it before it looks anything up. That covers
a direction the endpoint number lacks (`0x03`, `0x87`), numbers past the eight
endpoint registers (`0x08` and up), addresses with the reserved bits 4-6 set
(`0x12`, `0x7F`), and every endpoint but EP0 before `SET_CONFIGURATION`. Up to
`v1.6.2-beta.3` the AL94 core passed such an address on unchecked, which
corrupted RAM rather than just touching a register: `SET_FEATURE(ENDPOINT_HALT)`
on `0x0A` wrote the HAL's `OUT_ep[10]`, past its eight entries, and halted the
CDC bulk OUT `0x02`; `GET_STATUS` on `0x12` passed the in-use check of `0x02`,
then wrote the core's `ep_out[18]`, past its sixteen, and returned those two
bytes; `CLEAR_FEATURE(ENDPOINT_HALT)` on `0x08` re-armed EP0 OUT in the middle
of a control transfer. Only a buggy or hostile host sends these.

Up to `v1.6.2-beta.3` the composite class treated the endpoint address in
`wIndex` as an interface number. A Windows pipe reset sends
`CLEAR_FEATURE(ENDPOINT_HALT)`; usbser is expected to reset the CDC bulk pipes
when a COM port is opened (not yet captured on this hardware). For the CDC bulk
OUT `0x02` that request reached interface 2 (Vendor HID), whose handler STALLed
EP0 after the core had queued the status stage. The halt and the data toggle
were in fact reset, but the host saw the status stage STALL and the request
fail. Class or vendor requests addressed to an endpoint either went unanswered
or reached whichever interface had that number.

## USB Clock

The USB peripheral runs from HSI48. HSI48 is only factory trimmed, so
`HAL_PCD_MspInit()` (USER CODE in `Core/Src/usb.c`) enables the clock recovery
system (CRS) and locks HSI48 to the host's 1 kHz start-of-frame, with the HAL
defaults for error limit and trim. The Affine bootloader configures the CRS as
well, but its `HAL_DeInit()` before the jump resets APB1, CRS included. Up to
`v1.6.2-beta.3` the application therefore ran USB on HSI48 without CRS trimming
on every boot. Whether that caused any of the reported touch dropouts is not
known.

## Pass Timing

UsbTx_Task submits every IN transfer (keyboard, MI_01, vendor, CDC, MI_05) in
one pass. The host polls each interrupt endpoint once per 1 ms frame, and an
endpoint holds one report at a time: to be ready at every poll, a pass must
submit after one poll and be done before the next.

The CRS keeps USB (HSI48) on the host's frames, but the CPU and the RTOS tick
run from HSI16 through the PLL, which nothing trims: 600 to 960 ppm off the host
on the bench board. A pass on the 1 ms tick therefore slid across the host's
polls once every ~1.3 s. While it sat right after a poll, for 60 to 265 ms each
time, whatever it submitted waited a whole frame, the next pass found the
endpoint still busy, and MI_01 and MI_05 lost every other slot (mode-1 part 1
at 2 ms instead of 1).

The pass now follows the host's frames (`Core/Src/usb_sof_sync.c`). Each SOF
interrupt restarts TIM7 as a one-shot, and its update wakes UsbTx_Task 800 us
into the frame. Hosts poll interrupt endpoints early in the frame, so what a
pass submits is collected at the next frame's poll, before the next pass. The
pass clock that times the mode-1 window and the trace slots counts SOFs. Every
endpoint sends the same bytes as before.

- A pass also checks that what the previous pass submitted to MI_05 and MI_01
  was collected. If more than a quarter of those checks miss over 1024 passes
  (a host that polls where the pass sits), the pass moves to the next position:
  800, 133, then 467 us after SOF. A well-placed pass misses only the polls the
  host skips.
- Without SOF (suspended, detached, before enumeration) the pass runs on a
  2-tick timeout instead.
- The trace STATUS report shows whether a pass was SOF-placed, its position and
  the missed collections.
- `USB_SOF_SYNC_ENABLE=0` builds the old 1 ms pass.

TIM7 is otherwise unused: `MX_TIM7_Init()` still configures it, and
`usb_sof_sync_start()` reprograms it before the scheduler starts.

## Layout Guard

`tests/test_usb_stack.py` builds the real USB stack on the host and pins the
configuration, device, string and report descriptors and the container ID byte
for byte, for 1P and 2P. It also checks these rules:

- Every endpoint number is 1 to 7. The peripheral has eight endpoint registers
  and the HAL masks the number to 3 bits. AL94 numbers endpoints in sequence, so
  one more IN endpoint would turn the Touch HID into `0x88`, which aliases EP0.
  Setting `_USBD_CDC_ACM_COUNT` to 2 does exactly that.
- IN and OUT on the same number use one register with one transfer type. EP2 is
  the only mix (`0x82` interrupt IN, `0x02` bulk OUT). CDC opens first, so the
  register ends up as interrupt. Released firmware already runs this way.
- Every opened endpoint has its own single-buffered PMA buffer. Buffers are
  half-word aligned, do not overlap each other or the buffer table, and fit in
  the 1024-byte packet memory.
- The endpoint table above matches the descriptor.

Current PMA use (`Target/usbd_conf.c`), 510 of 1024 bytes:

| Buffer | Offset | Bytes |
|:--|:--|:--|
| Buffer table (8 endpoints) | `0x000` | 64 |
| `0x00` OUT / `0x80` IN | `0x040` / `0x080` | 64 / 64 |
| `0x81` | `0x0C0` | 14 |
| `0x82` | `0x0CE` | 24 |
| `0x83` / `0x01` | `0x0E6` / `0x126` | 64 / 64 |
| `0x84` / `0x02` / `0x85` | `0x166` / `0x1A6` / `0x1B6` | 64 / 16 / 8 |
| `0x86` | `0x1BE` | 64 |

## PMA Allocation Notes

The Custom HID OUT endpoint was removed, because the Custom HID collection is now
IN-only. CDC OUT was reduced to a 16-byte packet because it is kept only for
compatibility ingress. The freed PMA space is used by the Vendor HID IN/OUT
command reports.
