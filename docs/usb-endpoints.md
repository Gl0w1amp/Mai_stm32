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
| `0x81` | IN | Keyboard HID | Interrupt | 14-byte report | Keyboard/button emulation reports |
| `0x82` | IN | Custom HID | Interrupt | 24-byte firmware payload, 25-byte host input report | Button bitmap, sequence, piggybacked 34-channel touch bitmap, and benchmark reports; usage page `0xFFCA`, usage `0x0001` |
| `0x83` | IN | Vendor HID Command | Interrupt | 64-byte firmware report, 65-byte Windows HID report | Command responses, usage page `0xFFCA`, usage `0x0002` |
| `0x01` | OUT | Vendor HID Command | Interrupt | 64-byte firmware report, 65-byte Windows HID report | Host command input, usage page `0xFFCA`, usage `0x0002` |
| `0x84` | IN | CDC ACM Data | Bulk | 64 bytes | Legacy/live CDC output only |
| `0x02` | OUT | CDC ACM Data | Bulk | 16 bytes | Compatibility command ingress and app-jump requests |
| `0x85` | IN | CDC ACM Notification | Interrupt | 8 bytes | CDC serial-state/control notifications |
| `0x86` | IN | Touch HID | Interrupt | 64-byte report | Real-time touch strength stream, usage page `0xFF00`, usage `0x0031` |

## Transport Rules

New host tools should send commands through the Vendor HID Command interface and
read responses from Vendor HID IN. The command frame format is identical to the
legacy CDC command frame format, but Windows HID APIs expose a leading report-ID
byte. With the current descriptor the report ID is `0`, so host buffers are
typically 65 bytes and the firmware command frame starts at host buffer offset
`1`.

CDC ACM is still present for compatibility and for legacy/live output streams.
CDC OUT accepts older command senders and app-jump requests, but command
responses are routed to Vendor HID IN. CDC IN should be treated as the legacy
touch/status stream rather than a command response channel.

## USB Clock

The USB peripheral runs from HSI48. HSI48 is only factory trimmed, so
`HAL_PCD_MspInit()` (USER CODE in `Core/Src/usb.c`) enables the clock recovery
system (CRS) and locks HSI48 to the host's 1 kHz start-of-frame, with the HAL
defaults for error limit and trim. The Affine bootloader configures the CRS as
well, but its `HAL_DeInit()` before the jump resets APB1, CRS included. Up to
`v1.6.2-beta.3` the application therefore ran USB on HSI48 without CRS trimming
on every boot. Whether that caused any of the reported touch dropouts is not
known.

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
