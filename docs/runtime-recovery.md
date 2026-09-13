# Touch protocol acquisition and LED recovery

The v1.6.1 fixes preserve the USB reports and persistent settings layout.

## Touch protocol ambiguity

Checksum frames and legacy frames are both 70 bytes. A legacy frame's last
sensor byte can equal the 8-bit checksum of its preceding bytes. Repeating that
frame does not prove that the checksum layout is correct. The same ambiguity
can occur in the opposite direction when a checksum frame starts with `00 00`.

In the default auto mode, acquisition consumes frames that match both layouts
without publishing raw values, advancing the accepted-frame counter, or locking
either protocol. Rolling checksum history is retained. Two unambiguous accepted
frames are needed to lock the protocol; an ambiguous frame clears the confirmation
streaks. Once locked, normal parsing resumes for that protocol, including its
previously ambiguous idle frames. A link reset restarts acquisition.

This favors correct alignment over guessed input: a sensor that only emits
ambiguous frames can remain offline until its data changes. No timeout can
reliably resolve byte-for-byte identical formats. For a board with a known sensor
protocol, set this compiler definition for its firmware build:

| Definition | Behavior |
|---|---|
| `CAPSENSE_UART_PROTOCOL_HINT=0` | Default conservative auto acquisition |
| `CAPSENSE_UART_PROTOCOL_HINT=1` | Checksum layout only, with strict/rolling checksum validation |
| `CAPSENSE_UART_PROTOCOL_HINT=2` | Legacy layout only, with existing payload plausibility validation |

Use the sensor firmware/protocol or captured raw frames to select the hint. Do
not select it from the IO DLL version. These are compile-time settings, not new
USB commands or flash fields. This fix does not make new MI_01-only IO compatible
with pre-v1.6.0 firmware that lacks the touch bitmap.

## WS2812 DMA recovery

The LED task recovers a TIM3 channel 2 DMA error on its next service pass, or a
missing completion after 10 ms (normal frame transmission takes less than 1 ms).
Recovery masks interrupts, disables requests and the DMA channel, stops PWM,
clears old completion flags/IRQ state, and schedules the latest color frame.
The shared DMA buffer is not rebuilt before the stop succeeds. A failed stop is
retried. The ISR does not call blocking recovery or build a new frame.

This addresses stuck refresh. It does not establish that power, signal integrity,
RGB ordering, or host-generated color sequences are correct on a particular unit.

## UART compatibility

Reset (`0x10`), response-enable/disable (`0x7D` / `0x7E`), and DC Update (`0x3B`)
again receive the historical successful no-op reply when their command length is
correct. These are compatibility acknowledgments, not full implementations of
those operations. Unknown opcodes and malformed lengths remain rejected.

## Validation

Run `python -B -m unittest discover -s tests -v`. Native runtime tests require a
host GCC/CC compiler; set `HOST_CC` if it is not on PATH. The tests compile actual
firmware C with fake peripherals and cover protocol ambiguity, known protocol
selection, checksum corruption, fragmented input, rolling checksums, DMA faults,
stop/start failures, fast completions, timer wrap, and UART reply ordering.

For the pre-fix comparison, set `FW_TEST_REV=v1.6.1`. The 14 native tests give 10 failures and 4 passes
there, versus 14 passes with the fixes. This is an expected negative control.

Board validation is still required: cold-start each supported sensor protocol,
hold/release all touch zones, disconnect/reconnect the sensor and USB, run fast
LED/fade sequences, and capture raw UART/USB counters around any failure. Offline
tests do not measure the occurrence rate of hardware faults or prove live play.
