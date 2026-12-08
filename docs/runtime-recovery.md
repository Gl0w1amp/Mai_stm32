# Runtime recovery

None of this is in the v1.6.1 release. The touch-ambiguity rule, the WS2812 DMA
recovery and the first four LED-board no-op replies were fixed after v1.6.1 and
first shipped in `v1.6.2-beta.1`. Every section marked *(after beta.1)* was added
on top of that tag and has **not run on target hardware yet**; see
[Known limitations](#known-limitations) and the
[hardware validation checklist](#hardware-validation-checklist).

One of those sections is a regression fix that concerns the stable release too:
v1.6.1 and `v1.6.2-beta.1` reject the real game's multi-button color command
(`0x32`) with `ParamError`; see
[Accepted Length per opcode](#accepted-length-per-opcode-after-beta1).

USB report layouts, the existing stats frames and the persistent settings layout
are unchanged. The only new wire surface is the read-only
[`GET_RECOVERY_STATS`](communication-commands.md#get_recovery_stats-0x2c)
command (`0x2C`), which carries every counter and the fault record named below.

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

This favors correct alignment over guessed input. No timeout can reliably
resolve byte-for-byte identical formats; only changing data can (next section).
For a board with a known sensor protocol, set this compiler definition for its
firmware build:

| Definition | Behavior |
|---|---|
| `CAPSENSE_UART_PROTOCOL_HINT=0` | Default conservative auto acquisition |
| `CAPSENSE_UART_PROTOCOL_HINT=1` | Checksum layout only, with strict/rolling checksum validation |
| `CAPSENSE_UART_PROTOCOL_HINT=2` | Legacy layout only, with existing payload plausibility validation |

Use the sensor firmware/protocol or captured raw frames to select the hint. Do
not select it from the IO DLL version. These are compile-time settings, not new
USB commands or flash fields. This fix does not make new MI_01-only IO compatible
with pre-v1.6.0 firmware that lacks the touch bitmap.

### Tie-break for a persistently ambiguous stream *(after beta.1)*

A checksum sensor with a dead channel 0 starts every frame with `00 00`, so every
frame is ambiguous and the board stayed offline forever. In auto mode the parser
(UART4 RX ISR) now keeps a run of consecutive ambiguous frames:

- A frame extends the run only if its 69-byte sum differs from **both** of the
  last two distinct sums of the run, its byte 69 differs from **both** of the last
  two distinct byte-69 values of the run, **and** it satisfies a checksum form
  (plain or rolling) that every earlier frame of the run also satisfied.
- An identical repeat, or a return to the value before the last one, neither
  extends nor ends the run. A frame that shares no checksum form with the run
  restarts it at 1.
- Any unambiguous outcome (accepted frame or parse failure) and any link reset
  clears the run.
- At `CAPSENSE_AMBIGUOUS_CHECKSUM_LOCK_FRAMES` = 8 the link locks as the checksum
  protocol (protocol 1) and that eighth counted frame is published. The frames
  before it are consumed unpublished as before and counted in
  `ambiguous_frame_count`.

Why a legacy sensor cannot be locked as checksum by this:

- A legacy frame carries no checksum; byte 69 is sensor payload. Matching the sum
  of the other 69 bytes is a 1/256 coincidence per frame (2/256 allowing both
  forms). For **independent** frames, eight counted frames in one form leave at
  most (2/256)^8 = 2^-56, and any unambiguous legacy frame in between clears the
  run (two in a row lock legacy).
- Idle frames are not independent, so the run counts only what a near-static
  legacy stream cannot produce. A static idle frame that happens to collide has
  the same sum every time: the run stays at 1 however long it repeats.
- A legacy sensor whose last channel dithers 1 LSB across a byte boundary
  (`0xB000` <-> `0xAFFF`) moves byte 69 and the sum together: both states collide
  in the plain form and every frame brings a "new" sum. Counting any new sum
  locks such a sensor as checksum at frame 8 (reproduced on the host, touch
  case 9). One dithering channel reaches only those two states, which is why the
  sum must differ from the last **two** distinct sums.
- In the rolling form the sum equals the change of byte 69, so the same carry
  offers three sums (0, `0xFF`, 1), and a sum-only rule is beaten when a second
  channel dithers in step. Byte 69 itself still has only its two values, hence
  the byte-69 condition (in the plain form it is the same condition, because
  there the sum equals byte 69). Such streams never get past a run of 2. A third
  byte-69 value needs the last channel to move by more than 256 counts, that is,
  a touch.
- If byte 69 holds still while other channels change, the frame is not counted,
  and a new sum necessarily flips plain to rolling or back, which restarts the
  run.
- A false lock would not outlast changing data. Legacy frames then fail the
  checksum, 8 consecutive rejects trigger the existing automatic link reset, and
  detection restarts.

The price is availability, which is the fail-safe direction (offline, as before
the tie-break existed). A checksum stream that is static while idle does not
lock, and neither does one that only alternates between two frames (one channel
dithering 1 LSB): every counted frame must bring a sum and a byte 69 that are not
among the last two distinct values. A touch supplies that, and evidence
accumulates across touches. With noise on several channels the lock still takes
8 to 9 frames on average in the host models. Builds with hint 1 or 2 compile the
tie-break out.

### Undecided frames never reach the touch task *(after beta.1)*

Until a protocol is locked the parser accepts a frame only provisionally. In
particular a checksum-failed frame that starts with `00 00` is taken once as a
legacy frame, which is misaligned if the sensor really speaks the checksum
protocol. That frame used to be handed to the touch task, where it seeded the
zero baselines; once the tie-break had locked protocol 1, the rise-gated
baselines held zones touched until a link reset. Host end-to-end run with the
real parser and the real `capsense_core.c`, one corrupted frame in the undecided
window: 34 of 34 zones stuck after 3000 frames before, 0 of 34 now.

In auto builds `capsense_take_latest_snapshot()` now copies a frame to the touch
task only when `capsense_protocol_version != 0`. An undecided frame is dropped
there and `capsense_data_ready` is cleared, inside the critical section that was
already there. The ISR-side bookkeeping of a provisional accept (accept counters,
frame counter, last-good tick) is unchanged.

- The first touch snapshot is the frame that locks the protocol: the second good
  frame of a normal checksum or legacy sensor, one frame later than before, or
  the eighth counted frame of the tie-break.
- Until lock, the raw debug stream and the raw CDC report read zeros, because
  both read the published copy. The link LED and the ONLINE flag already keyed on
  the locked protocol and behave as before.
- A link whose good frames never come two in a row now publishes nothing, where
  it used to publish each good frame provisionally.
- Builds with `CAPSENSE_UART_PROTOCOL_HINT` 1 or 2 are unchanged and publish from
  the first good frame: they parse one layout only, so no frame can be
  misaligned.

## A/D idle baseline *(after v1.7.2-beta.1)*

Field report: after some play, the outer ring's idle values in the Universals
Hub climb (up to 143 of a 170 threshold on one zone) while B, C and E stay at
2. The Hub shows `delta * 999 / 16384 + 2`, so one display unit is about 16
counts.

The A and D zones run the hold machine. Its idle baseline
(`capsense_update_idle_baseline()`) was one-sided: it fell by a fifth of any
dip, but rose only while the raw stayed within
`CAPSENSE_BASELINE_RISE_MARGIN` (128) of it.

A hand moving in drives one-frame negative spikes of up to several hundred
counts. The field traces of 2026-09-25 show them on A1 and A2, down to -376.
Each spike pulled the baseline down by 40 to 76. After two spikes close
together the raw sat more than 128 above the baseline, and the baseline never
rose again until a link reset or a reboot. It sank as far as the deepest spike.

That offset is added to every delta of the zone, so the zone grew more
sensitive as the session went on. An offset that reaches the threshold is a
phantom touch. Worse, once the offset passed the margin the baseline also
stopped following any upward drift of the raw, so a slow warm-up of the panel
went straight into the delta as well. B, C and E use a symmetric average and
never had this.

One change, in the idle branch only:

| Constant | Value | Rule |
|---|---|---|
| `CAPSENSE_BASELINE_RECOVER_STEP` | 1 | With the raw above the margin and under min(variance limit 1000, threshold / 2), the baseline climbs 1 count per frame, but only while no channel reports a touch. |

- An offset that has formed is returned at one count per PSoC frame, in the
  frames with no touch anywhere. The touch bits that gate it are this pass's
  for the zones already processed and the previous frame's for the rest, so a
  step comes at most one frame late.
- An upward drift of the raw is followed again.
- A hand held still over a zone, touching nothing, can lift the baseline by at
  most half a threshold, at one count per frame. When the hand leaves, the
  baseline comes down at the usual fall rate.
- An offset above the band is not recovered and stays until a reseed. For
  example, 2300 counts against a threshold of 2755 is above the band, because
  the band ends at the variance limit of 1000. The recovery is what keeps such
  an offset from building up in the first place (touch case
  `test_an_offset_over_the_recovery_band_is_not_recovered`).

What stays the same: the fall (a fifth of the gap per frame, which decides how
soon a zone is ready again after a real drop), the slow follow inside the
margin, the enter and release decisions, the freeze reference of a held
contact, the release tail and the B/C/E path. Per frame the change costs one
compare, plus a scan of the 34 touch bits on frames where a zone sits in the
recovery band.

The step is per PSoC frame. The board in the traces sends about 72 frames per
second; on a faster PSoC it acts proportionally faster in wall-clock time.

A per-frame cap on the fall (16 counts on the first deep frame) was built and
replayed as well, and left out. It also needs a flag bit in the checkpoint
and delays a lasting drop by one frame. On the traces, with the recovery
already in, it changed nothing measurable: 9.18 % against 9.27 % of untouched
A/D frames over 0.1 threshold. Without the recovery it did not stop the
offset. Its one gain is a synthetic worst case, a one-frame spike every half
second with a touch between each pair: the recovery alone settles about 240
counts under the idle level and returns once the spikes stop (touch case
`test_spikes_between_touches_stay_bounded_and_recover`).

### Replay of the field traces

18 field sessions (178,118 PSoC frames, one board, A threshold 1936, D 788)
were replayed through the real `capsense_core.c` and compared with
`v1.7.2-beta.1`.

| | Starts on the same frame | Starts later | Gone | Ends earlier |
|---|---|---|---|---|
| Recovery | 34,997 of 35,074 | 78 by one frame, 1 by two | 9 | 22 |

- No touch starts earlier, and no new touch appears.
- Every touch that starts later or is gone is offset removal, not lost
  sensitivity. Measured against the zone's own idle floor (the 10th percentile
  of its raw 5 to 60 frames before the touch):
  - the released baseline sat 0.00 to 0.26 thresholds under the floor;
  - the new one sits 0.23 under to 0.02 over, never higher;
  - these touches crossed the threshold only by the offset: their delta at the
    start was 1.00 to 1.19 thresholds, and the peak of the vanished ones 1.00
    to 1.15.
- The earlier ends are on zones whose offset recovered. A held contact is
  measured against the baseline frozen at its start, so with the offset gone
  its delta falls under the release level a frame sooner.
- Against the game's own judgement log (15 sessions, 7,552 judged notes),
  every note is judged with the same result as on `v1.7.2-beta.1`.
- Played back to back from a clean boot (the three sessions of 2026-10-01
  that are minutes apart), the release's idle offsets reach A1 0.20, A8 0.19
  and A2 0.18 of the threshold; with the recovery no A/D zone is over 0.05.
  With an upward raw drift of 1500 counts added over those sessions, the
  release reaches A1 0.71 and A2 0.61 (the baseline no longer follows once the
  offset passed the margin); with the recovery no A/D zone is over 0.05.

## WS2812 DMA recovery

The LED task recovers a TIM3 channel 2 DMA error on its next service pass, or a
missing completion after 10 ms (normal frame transmission takes less than 1 ms).
Recovery masks interrupts, disables requests and the DMA channel, stops PWM,
clears old completion flags/IRQ state, and schedules the latest color frame.
The shared DMA buffer is not rebuilt before the stop succeeds. A failed stop is
retried. The ISR does not call blocking recovery or build a new frame.

This addresses stuck refresh. It does not establish that power, signal integrity,
RGB ordering, or host-generated color sequences are correct on a particular unit.

### Recovery counters *(after beta.1)*

A unit that silently recovers many times a second looked healthy. Three counters
since boot now make that visible. No host command and no LED reset clears them.

| Counter | Incremented |
|---|---|
| `dma_error_count` | In the DMA error ISR, once per flagged transfer error |
| `recovery_count` | In the LED task, once per completed recovery |
| `timeout_recovery_count` | Same place, when no error was flagged: the completion never arrived |

`recovery_count - timeout_recovery_count` is the number of flagged recoveries. If
it exceeds `dma_error_count`, a DMA start was refused outright (`HAL_ERROR`); a
start refused with `HAL_BUSY` is recovered by the 10 ms timeout and counts as a
timeout recovery. A persistent fault shows as a count climbing at about 1000/s
(error interrupt) or 100/s (lost completion). There is deliberately no backoff:
the LED task always sleeps 1 ms per pass, so a recovering pass costs the same as
an ordinary pass during a fade.

## LED board UART

Reset (`0x10`), response-enable/disable (`0x7D` / `0x7E`), and DC Update (`0x3B`)
again receive the historical successful no-op reply when their command length is
correct. These are compatibility acknowledgments, not full implementations of
those operations. Unknown opcodes and malformed lengths remain rejected.

### Remaining no-op opcodes *(after beta.1)*

`v1.6.2-beta.1` still answered four opcodes of the board protocol with
`CommandUnknown` that v1.6.0 had acknowledged. They are acknowledged again, with
status Ok and an empty reply payload. The full no-op set is now:

| Opcode | Name | Length | Note |
|---|---|---|---|
| `0x10` | `ResetCommand` | 1 | No MCU reset |
| `0x11` | `SetTimeout` | any, at least 1 | New. Payload ignored, not echoed |
| `0x3B` | `SetDcUpdate` | 1 | |
| `0x3F` | `SetDc` | 7 | New. Start, end, skip and three values; no speed byte |
| `0x7D` | `SetEnableResponse` | 1 | |
| `0x7E` | `SetDisableResponse` | 1 | Replies are not suppressed |
| `0x82` | `SetLedDirect` | any, at least 1 | New. Renders nothing |
| `0xFD` | `SetBootMode` | any, at least 1 | New. Never enters a bootloader or resets |

Length is the frame Length field (opcode plus payload). The 7 of `0x3F` is what
the game sends (capture, next section). `0x11`, `0x82` and `0xFD` never occur in
that capture; the payload `PacketReq` in `mai2led.h` declares for them (1, 33 and
0 bytes) is a guess, nothing reads it and the checksum already guards the frame,
so no Length is enforced for them: a wrong guess would turn a start-up sequence
that v1.6.0 acknowledged into a `ParamError`.

### Accepted Length per opcode *(after beta.1)*

v1.6.1 started to validate the Length field and demanded 7 for
`SetLedGs8BitMulti` (`0x32`). The real game sends Length 8: start, count (the
`end` field), skip, R, G, B and a speed byte that only the Fade variant uses.
**v1.6.1 (stable) and `v1.6.2-beta.1` therefore answer every multi-button color
command of the game with `ParamError` and render nothing.** That is a regression
against v1.6.0, which had no Length check. It is fixed: `0x32` accepts Length 8
and, for a host that leaves the unused speed byte out, Length 7; both render the
same, and the handler never reads the skip or speed byte. The host test replays
the captured game frames byte for byte; with `FW_TEST_REV=v1.6.1` and
`FW_TEST_REV=v1.6.2-beta.1` it fails at "captured frame 0: 0x32 Length 8".

A strict Length is enforced only on evidence:

| Opcode | Name | Accepted Length | Basis |
|---|---|---|---|
| `0x10` | `ResetCommand` | 1 | Capture |
| `0x11` | `SetTimeout` | 1 to 35 | Not in the capture, not validated |
| `0x31` | `SetLedGs8Bit` | 5 | Capture |
| `0x32` | `SetLedGs8BitMulti` | 7 or 8 | Capture (8); 7 is the speed byte left out |
| `0x33` | `SetLedGs8BitMultiFade` | 8 | Capture |
| `0x39` | `SetLedFet` | 4 | Capture |
| `0x3B` | `SetDcUpdate` | 1 | Capture |
| `0x3C` | `SetLedGsUpdate` | 1 | Capture |
| `0x3F` | `SetDc` | 7 | Capture |
| `0x7B` | `SetEEPRom` | 3 | What the handler reads (address, data) |
| `0x7C` | `GetEEPRom` | 2 | Capture |
| `0x7D`, `0x7E` | `SetEnableResponse`, `SetDisableResponse` | 1 | Carries nothing |
| `0x82` | `SetLedDirect` | 1 to 35 | Not in the capture, not validated |
| `0xF0`, `0xF1`, `0xF3` | `GetBoardInfo`, `GetBoardStatus`, `GetProtocolVersion` | 1 | Capture |
| `0xF2` | `GetFirmSum` | 1 | Carries nothing |
| `0xFD` | `SetBootMode` | 1 to 35 | Not in the capture, not validated |

"Capture" is a public bus capture of the game's host frames (Sucareto/Mai2Touch,
`Mai2LED/Mai2LED-Data.txt`), recorded against a Mai2LED emulator board, not an
official LED board; the native `mai2led` test replays those frames. 35 is
the parser's limit: a frame with a larger Length is dropped without a reply.

A known opcode with a Length outside its range gets `ParamError` (`0x04`),
renders nothing and does not take host control; any other opcode gets
`CommandUnknown` (`0x03`). Length counts the opcode, so a Length-0 frame carries
no command: its checksum byte is looked up as the opcode and the frame is
answered with `ParamError` or `CommandUnknown` (not at all if that byte is 0),
never acknowledged.

### Resync after a truncated frame *(after beta.1)*

A frame cut short on the wire used to swallow the start of the next frame, so
every glitch also cost the following valid command; even a stray `0xE0` did. An
unescaped Sync (`0xE0`) inside a partly decoded frame now drops the partial frame
and restarts decoding at that Sync. The same applies after a pending escape
(`0xD0 0xE0` is malformed) and at the checksum position. The dropped frame gets no
reply, like a bad checksum. Well-formed traffic decodes exactly as before (a
differential fuzz against the old parser gave byte-identical replies). This
relies on the host escaping every `0xE0` inside a frame, as the protocol requires.

## USB IN in-flight watchdog *(after beta.1)*

Each IN path (CDC, Custom HID, Vendor HID, Keyboard HID, Touch HID) has a ready
gate that the DataIn completion ISR raises, and a watchdog in `UsbTx_Task` that
aborts a transfer still pending after 50 ms so a lost completion cannot strand
the endpoint. The abort resets the class state and re-arms the gate in software
only: on the STM32G4 USB FS device `USBD_LL_FlushEP()` ends in
`USB_FlushTxFifo()`, which is an empty function, so the endpoint itself is not
flushed and a resubmit rewrites the buffer of an endpoint that may still be
valid. No torn packet has been observed; it is listed for the hardware
checklist.

Up to v1.6.0 the CDC gate was armed after the submit. A completion that beat
that write left the gate closed until this watchdog gave up, a 50 ms hole in
the touch `STAT` stream each time, not a permanent stall. The Touch HID gate had
the same bug but no watchdog before v1.6.1, so there one hit stopped touch until
a replug.

Two defects are fixed:

- The task read the gate and the start tick with separate loads. A completion
  landing between them made the decision run on mixed state: a bogus abort (one
  dropped touch frame or a resent keyboard report), and a CDC latency stat of
  roughly the uptime.
- For the four HID paths, start tick 0 doubled as "idle", so a transfer submitted
  at tick 0 never timed out.

Each service pass now copies `(ready, armed, start_tick)` once inside a PRIMASK
section of three loads and decides from that copy through one pure helper with
wrap-safe subtraction. The HID gates carry an explicit `armed` flag. Arming
(`ready=0, armed=1, start_tick=now`) is three stores under the mask, still before
the submit. One set-idle helper is the only place that raises a HID gate and it
always disarms. CDC passes the snapshotted tick into its stall recovery. No USB
stack function is called with the mask held.

CDC also times a class that reports BUSY with no reporter-owned transfer behind
it: the first pass that sees it arms the timer, one abort follows at the 50 ms
give-up time, and a completion that raced the observed BUSY leaves a stale arm
that the next pass drops without an abort. The HID paths have no such coverage
(see [Known limitations](#known-limitations)).

Residual race, by design: a completion that lands after the snapshot but before
the abort can only belong to a transfer that was already over the timeout.
Aborting it is the intended recovery and is counted once.

`cdc_abort_count`, `custom_abort_count`, `vendor_abort_count`,
`keyboard_abort_count` and `touch_abort_count` count **successful** watchdog
aborts since boot. On a healthy bus they stay 0.

## Latched deadlines *(after beta.1)*

`(int32_t)(deadline - HAL_GetTick()) > 0` turns true again 2^31 ms (24.86 days)
after any deadline, including a never-armed 0, and stays true until the tick wraps
at 49.7 days. Two timers polled every 1 ms by `UsbTx_Task` had this form:

| Timer | Duration | Effect while wrongly "active" |
|---|---|---|
| Benchmark quiet period (`benchmark.c`) | 30 ms plus the requested delay | CDC live stream silenced |
| Heartbeat hold (`serial_commands.c`) | 300 ms | Host-active key mapping kept, normal key mapping suppressed |

Each deadline now has an `armed` latch. `active()` returns 0 when not armed, 1
while the signed difference is positive, and otherwise clears the latch, so an
expired deadline is never compared again. Arm and read-decide-clear each run in
one PRIMASK section, because `UsbTx_Task` preempts the tasks that arm.
`benchmark_quiet_until_ms` is no longer exported; callers use
`benchmark_quiet_arm(duration_ms)`. Durations and the boundary (inactive exactly
at the deadline) are unchanged. Any failure of the latch degrades to "inactive",
which is the normal operating state.

## LED host timeout *(after beta.1)*

`LED_ConfigSet()` (`led_state.c`, behind the `LED_CONFIG` `0x2B` write) stored a
new host timeout without touching the host deadline; only a host LED frame armed
it. Enabling the timeout (0 to N) while host-controlled left the deadline at 0:
below 2^31 ms of uptime (24.86 days) host control was dropped at once, above it
the timeout never fired, in both cases until the next host LED frame. A change
between two non-zero timeouts kept the old deadline.

An accepted write while the LEDs are host-controlled now re-arms the deadline
from the moment of the command: `now + timeout`, or 0 (timeout disabled) for a
zero timeout. That is the rule `LED_NotifyHostControl()` applies to a host LED
frame. It also applies to a write that leaves the timeout value unchanged, so
every accepted `LED_CONFIG` write under host control restarts the timeout; at
worst host control lasts one timeout longer. A rejected write (`idle_effect` of 2
or more, timeout above 10000 ms) changes nothing and re-arms nothing. A write in
any other mode only stores the value: it neither takes host control nor arms a
deadline, and the next host LED command starts the timeout. The reply to the
write reports a `remaining` of the new timeout, less any tick that passes before
the reply is built; it read 0, or 65535 above 2^31 ms of uptime, before. The only
caller holds `LED_StateLock`, as does every other reader and writer of the
deadline.

## Reset guard *(after beta.1)*

`Core/Src/reset_guard.c`. Dead ends that used to spin forever now record why and
reset, an independent watchdog catches hung tasks, and a retained record stops
either from becoming a reset loop.

**Fault paths.** HardFault, MemManage, BusFault, UsageFault, NMI,
`Error_Handler`, `configASSERT`, the FreeRTOS stack-overflow hook
(`configCHECK_FOR_STACK_OVERFLOW` = 2) and the malloc-failed hook call
`reset_guard_fault(reason, pc, lr)`: interrupts off, write the record,
`NVIC_SystemReset()`. No RTOS or HAL call is involved. The four fault handlers
are naked shims that pick MSP or PSP and read the stacked PC/LR only if the frame
pointer is word-aligned and inside SRAM. The stack-overflow hook stores the TCB
address in `pc` and the first four task-name characters in `lr`; the other
software paths store their return address in `pc`.

**Boot classification.** `reset_guard_boot()` runs in `main()` right after the DFU
request check, before HAL init. It reads and clears the `RCC->CSR` reset flags.
The application only ever starts behind the Affine bootloader, whose jump path
calls `HAL_RCC_DeInit()`, and that ends by setting `RMVF`. On the shipped boot
chain `RCC->CSR` therefore always arrives with **no** reset flag, and the cause
is taken from the retained record:

| Order | Retained record | Cause |
|---|---|---|
| 1 | Pending fault reason | `FAULT` |
| 2 | "Watchdog armed" marker | `WATCHDOG` |
| - | Neither, or no valid record | `OTHER` |

Behind the bootloader the cause is therefore only ever `OTHER`, `WATCHDOG` or
`FAULT`. Power-on, an NRST press while the watchdog is not armed and every
intentional reset (RESET command, role change, DFU or bootloader entry) all
report `OTHER`.

If any reset flag (`OBLRSTF`, `PINRSTF`, `BORRSTF`, `SFTRSTF`, `IWDGRSTF`,
`WWDGRSTF`, `LPWRRSTF`) is still set, `RCC->CSR` is authoritative instead. That
is a start from a debugger without the bootloader, or a bootloader that
preserves the flags. `POWER_ON`, `PIN` and `SOFTWARE` can only be reported on
this path:

| Order | Flag | Cause |
|---|---|---|
| 1 | `BORRSTF` | `POWER_ON` |
| 2 | `IWDGRSTF` or `WWDGRSTF` | `WATCHDOG` |
| 3 | `SFTRSTF` | `FAULT` if the record holds a pending reason, else `SOFTWARE` |
| 4 | `PINRSTF` | `PIN` (checked last: every internal reset also sets it) |
| - | `OBLRSTF` or `LPWRRSTF` only | `OTHER` |

`WATCHDOG` and `FAULT` increment `consecutive_unhealthy`; every other cause
clears it. The pending fault reason is consumed on the boot that reports it.

**Armed marker.** The marker is bit 7 of the record's pending-fault-reason byte;
it is masked out of `last_fault_reason`. It is written, inside a critical
section, *before* the IWDG start key, so the watchdog never runs with the marker
clear. Every boot clears it when it consumes the record (any reset stops a
software-started IWDG), and safe mode never sets it. Every intentional reset
calls `reset_guard_prepare_intentional_reset()` as the last statement before
`NVIC_SystemReset()`: interrupts off for good, marker cleared, the rest of the
record kept. It is wired into the RESET and `SET_CONTROLLER_ROLE` handlers,
`Request_DFU_Mode_And_Reset()` and `Request_Affine_Bootloader_And_Reset()`
(`EXIT_DEBUG_MODE` does not reboot); `tests/test_reset_guard.py` fails if any
`NVIC_SystemReset()` in `Core/Src` lacks it (`reset_guard_fault()` is the one
exempt site). A reset site that forgets the call is fail-safe: once the
watchdog is armed it is counted as one `WATCHDOG` reset.

**Accepted false positive.** An NRST press, a debugger reset through the
bootloader, or a brief power dip or quick replug that SRAM survives, while the
watchdog is armed, cannot be told from a watchdog reset and is counted as
`WATCHDOG`. Three in a row, each before its boot has run healthy for 60 s, give
one safe-mode boot. They never lead to the bootloader hand-off, which needs a
real fault record on the boot that reaches the limit. A power-on after which the
SRAM content has decayed fails the record check and reads as "no history": cause
`OTHER`, count 0.

**Watchdog.** All five tasks (Touch, Button, Command, LED, UsbTx) check in at the
top of their loops. `UsbTx_Task` runs the supervisor every pass and feeds the
IWDG only when all five have checked in since the last feed. The IWDG runs from
the LSI at /64 with reload 1999: 4.0 s nominal, 3.7 s at the fastest LSI. It is
started only after the first complete check-in round, or after a 10 s init grace
period if a task never arrives (that is a hang; the watchdog is armed and left to
expire). The longest legitimate gap found in the task-loop audit is about 0.5 s.
The IWDG freeze bit for debugger halts is set before the start. 60 s of rounds
no more than 1 s apart mark the boot healthy and clear the count in the record.
The healthy mark keeps the armed marker while the watchdog runs, so a hang after
the first minute is still reported as `WATCHDOG`, with count 1.

**Safe mode.** With `consecutive_unhealthy` at 3 or more, the IWDG is never
started for that boot, which is exactly the behavior before the reset guard
existed; nothing else depends on safe mode. It lasts one boot: it never sets the
marker, so behind the bootloader the reset that ends it reads `OTHER` and clears
the count, unless it is a recorded fault, which goes to the hand-off below. The
same 60 s healthy rule also clears the count.

This is what bounds a hang. Each watchdog reset boots with the marker still set
and is counted; the third in a row, each before its boot has run healthy for
60 s, boots in safe mode, where the hang freezes the board as it did before the
reset guard instead of resetting and re-enumerating USB every 4 to 5 s. A hang
that only recurs after more than 60 s of healthy running is reset every time
with count 1 and never reaches safe mode; that forgiveness is deliberate.

**Bootloader hand-off.** If the third unhealthy reset in a row is a `FAULT`, the
image cannot stay up. The record is cleared and
`Request_Affine_Bootloader_And_Reset()` (the same marker path as the bootloader
command) leaves the board in the Affine bootloader so it can be re-flashed. A
watchdog loop ends in safe mode instead, not in the bootloader. Because the
hand-off clears the record, the PC/LR of that third fault is never reported;
read them after the first or second fault.

**Retained record.** 16 bytes at `0x20007F10`, outside every linker region of the
application and the bootloader (RAM `LENGTH` `0x7F00` in both). The reserve
`0x20007F00`-`0x20007FFF` has two tenants: the DFU / bootloader request marker
word at `0x20007F00` and this record. The Affine bootloader clears its request
(`0x424F4F54`) only when no host talks to it in its 1 s auto-boot window; a
flash whose first frame lands inside the window ends with BOOT_APP and left the
word set, so the next software reset (typically a 1P/2P switch) stayed in the
bootloader. Since v1.7.0-beta.2 the app clears a stale request at boot, after
the DFU check and before `reset_guard_boot()` (`tests/test_boot_request_marker.py`). Its fields are magic `0x5247`,
`consecutive_unhealthy`, the pending fault reason with the armed marker in bit 7,
fault PC, fault LR and a check word `~(head ^ pc ^ lr)` written last. Garbage
after power-on and a record torn by a reset both fail the check and read as "no
history". The task-context rewrites (arming, healthy mark) run with interrupts
masked.

## Reading the diagnostics

`GET_RECOVERY_STATS` (`FF 2C 00 2B`) returns the reset cause, the fault reason
with PC/LR, `consecutive_unhealthy`, the watchdog-running and safe-mode flags,
and the counters above. On a board behind the bootloader the reset cause is only
ever 0 (`OTHER`), 4 (`WATCHDOG`) or 5 (`FAULT`); 0 is the normal value after a
power-on and after every intentional reset. It has no reset form. Three of its
counters are cleared by the reset forms of older commands:
`ambiguous_frame_count` by `0x18` with payload `01`, `cdc_abort_count` by
`0x19 01`, `touch_abort_count` by `0x29 01`
(`scripts/touch_hid_monitor.py --reset-stats` sends the last one). Do not send
them during a soak. No host tool parses `0x2C` yet. While the RAW debug stream is
on, its frames share the Vendor HID IN pipe with command replies, so match the
reply by opcode.

## Known limitations

- None of the *(after beta.1)* behavior has run on a board. Host tests execute
  the real C, but every peripheral is a fake.
- Any `configASSERT`, stack overflow or failed allocation that used to hang, or
  went unnoticed, now resets the board. Three in a row leave it in the
  bootloader. Whether the bootloader then waits for a host or times out back
  into the application has not been observed.
- Safe mode means no watchdog at all for that boot.
- Behind the bootloader the reset cause cannot tell power-on, NRST and
  intentional resets apart (all `OTHER`), and an NRST press or a power dip that
  SRAM survives while the watchdog is armed counts as `WATCHDOG` (the accepted
  false positive above). That the bootloader clears the reset flags was read
  from its source (`HAL_RCC_DeInit()`), not observed; if an installed bootloader
  keeps them, the `RCC->CSR` path applies instead.
- The whole classification rests on the record and its marker surviving the
  reset and the pass through the bootloader. The boot-request marker next to it
  is field-proven; the record itself has not been observed on a board.
- A HardFault or NMI can preempt a task-context rewrite of the record (PRIMASK
  does not mask them). The torn record reads as "no history": the count restarts,
  the fault itself is still reported on the next boot.
- A fault before `reset_guard_boot()` runs (SystemInit, `.data` copy, DFU check)
  is not counted; it resets in a loop where it used to spin.
- A host that floods CDC OUT at bus rate for more than 4 s can starve the
  idle-priority LED and Button tasks and cause a watchdog reset. The same flood
  froze buttons and LEDs before. The 3-reset limit bounds it: each of those
  resets is classified `WATCHDOG` from the armed marker, and the third one within
  the 60 s healthy window boots in safe mode, where the flood freezes buttons
  and LEDs again instead of resetting.
- Task stack use is a static estimate (largest frame 176 B, worst chain about
  43 % of the Command task's stack). No high-water mark has been read on target.
- The tie-break cannot lock a checksum stream whose bytes never change or only
  alternate between two frames, and only helps if the real failing sensor matches
  the modelled one (checksum protocol, dead channel 0).
- A **rolling**-checksum sensor whose frames are also legacy-plausible (dead
  channel 0) mis-locks as legacy whenever the rolling accumulator misses a frame
  while the protocol is undecided: a mid-stream join, which is the normal
  power-up case because `capsense_init()` does not reset the PSoC, or a single
  corrupted or dropped frame. Such a frame fails both checksum forms, is taken
  provisionally as legacy, the next good frame fails too, and two in a row lock
  legacy. From then on every `00 00` frame is accepted without a checksum, so
  misaligned values are published with no parse failure and no automatic reset.
  The same happens on v1.6.1 and `v1.6.2-beta.1`. The tie-break helps such a
  sensor only when both sides start in step, for example after a link reset,
  which pulses the PSoC reset line (not verified on hardware). Workaround: build
  with `CAPSENSE_UART_PROTOCOL_HINT=1`. The evaluated cure, adopting byte 69 as
  the rolling accumulator on a provisional legacy accept, was not adopted: a
  static legacy idle frame whose 69-byte sum is 0 would then no longer lock
  legacy within its two frames but only at the first touch (touch case 13 guards
  this). If such sensors exist in the field, that trade-off is the owner's call.
- A 2P board in direct mode needs NumLock on (its ring keys are keypad keys),
  and the board can neither see nor set NumLock without a report-descriptor
  change. Direct-mode users updating from `v1.6.2-beta.3` or earlier must drop
  any `[button]` remap made for the old keys, and a board played as 1P must be
  on role 1. A binding made by hand for `F5`/`F6` stops working: the Select pins
  now send segatools' Select keys. The release notes must carry the migration
  list in
  [Keyboard HID](usb-endpoints.md#keyboard-hid).
- Host software does not all read the function-button byte as the firmware
  sends it (see [Button Bytes](communication-commands.md#button-bytes)): no
  released Rust Affine_IO or CurvaMods does, and the C Affine_IO `v0.1.x` gives
  several credits per Coin press. The firmware cannot fix this; the release
  notes should name the host versions that decode the byte correctly.
- The LED-board Length table rests on one public capture recorded against an
  emulator board, not on a capture from this hardware. `0x7B`, `0x7D`, `0x7E` and
  `0xF2` keep a strict Length without capture evidence; none of them renders.
- Older issues left unchanged: no watchdog coverage for a HID class that is BUSY
  while its gate is idle; one stranded touch transfer counts `dropped_frames`
  twice; the LED-board TX queue holds 8 replies while one DMA burst can hold 10
  frames; a Length-0 LED-board frame is answered (`ParamError` or
  `CommandUnknown`, echoing its checksum byte as the opcode) instead of being
  dropped; a benchmark `delay_ms` near 2^31 silences the CDC live stream for
  about 24.8 days.

## Host tests

```
python -B -m unittest discover -s tests -p "test_*.py" -v
```

On Windows use the `py` launcher (`python3` can be the Store stub). CI runs the
same discovery before every build. The native tests need a host C compiler:
`HOST_CC`, else `gcc`/`cc` on PATH, else `C:\msys64\mingw64\bin\gcc.exe`.

`tests/native_harness.py` splices real firmware source into a fixture in
`tests/native/` at its `/* FIRMWARE_MODULE */` marker, compiles it with
`-std=c11 -O2` and runs `<exe> <case>`, one test method per case number (an
unknown case exits 2). The fixtures supply fake peripherals, a fake tick and, for
the USB and deadline tests, critical-section stubs that fire the ISR at the first
instant the real interrupt could run. The touch fixture takes the tie-break
threshold from `capsense_internal.h` (the runner passes it as a `-D` define).
`NativeBuilder.build_tree()` compiles complete files as separate translation
units instead, for the AL94 USB stack. Host stand-ins for `main.h` and `usb.h`
are in `tests/native/usb_stack/`.
`reset_guard_test.c` defines `__USE_MINGW_SETJMP_NON_SEH` before `<setjmp.h>`;
without it the fixture crashes on MinGW-w64 when built at `-Os`.

| File | Tests | Covers |
|---|---|---|
| `test_runtime_recovery.py` | 28 | Touch (16): ambiguity, tie-break, two-state carry and two-content rolling streams, undecided frames kept from the task, hints. WS2812 (6): recovery and counters. LED board (6): replies, no-op opcodes, resync, captured game frames and the `0x32` Lengths |
| `test_usb_inflight_watchdog.py` | 17 | Complete `usb_reporter.c` against a fake USB device: tick 0, completion races, wrap, counters, the CDC orphan class-BUSY path; source checks for the masked snapshot |
| `test_usb_reporter_cdc_recovery.py` | 4 | Source-level checks of the CDC stall recovery |
| `test_deadline_wrap.py` | 19 | Both latched deadlines across 2^31 and 2^32, never-armed, preempted arm; the COM-port heartbeat hold runs the same seven cases (one test, seven subtests) |
| `test_led_state_timeout.py` | 11 | Complete `led_state.c` with a fake tick and mutex: host timeout re-armed by `LED_CONFIG` below and above 2^31 ms and across the wrap (8); source checks of the locking contract and the re-arm branch (3) |
| `test_reset_guard.py` | 27 | Complete `reset_guard.c` against fake RCC/IWDG/DBGMCU across simulated boots (18; the `test_real_chain_*` cases boot with `RCC->CSR` == 0 every time, as behind the bootloader); static wiring of every dead end, task loop and intentional reset (9) |
| `test_boot_request_marker.py` | 5 | Real `Check_DFU_Request()` and `Clear_Stale_Affine_Bootloader_Request()` on a host copy of the `0x20007F00` word: a stale Affine request is cleared at boot, the DFU request still goes to DFU, other values stay; static wiring: `main()` clears after the DFU check and before `reset_guard_boot()`, and only the request and the clear write the word |
| `test_recovery_stats_command.py` | 6 | Byte-exact `0x2C` reply, one-report size, flags, no reset form, older frames pinned, opcode unique |
| `test_cdc_live_stream.py` | 15 | Complete `usb_reporter.c` with the real frame builders and the real `{STAT}` / `{HALT}` / `HEART_BEAT` handlers: a heartbeat does not take the COM port from a game that enabled touch scan; a heartbeat on the COM port takes it back for a CDC IO DLL; only a heartbeat on the COM port selects the binary stream, so a game's handshake and `{HALT}` next to a vendor-HID heartbeat never see `FF 01`; a heartbeat or `{RSET}` / `{HALT}` / `{STAT}` ends debug mode; rate limit, debug, benchmark-quiet and RAW_34 gating unchanged |
| `test_command_transport.py` | 20 | Complete `serial_protocol.c`, `usb_reporter.c`, `serial_reports.c` and `serial_commands.c` (every handler, real dispatch) against a fake USB device: replies go back on the transport the command came in on (13 reply paths, per command, whole between binary-stream frames; vendor replies never reach the game's port); the focus stream's JustFloat frames stay whole next to COM-port acks and a full queue; `0x10` / `0x1B` / `0x21` / `0x25` reset at the ack's IN completion plus the 50 ms read grace, never later than the old 100 / 200 ms; `TO_DEBUG_MODE` refused during an IO DLL session or while a game reads the COM port, accepted once the game has gone or when the port's owner asks; debug mode ended by a heartbeat or `{RSET}` / `{HALT}` / `{STAT}`; a late `EXIT_DEBUG_MODE` after that replies ok and leaves the LEDs alone; source checks of the Command_Task loop, the reply router and the removed blind delays |
| `test_button_reclosure.py` | 8 | Complete `button.c` against fake GPIO at one scan per 3 ms: measured rebound shapes and chains dropped, a real re-press 18 ms late with no extra edge, both limits, first press and release undelayed, function pins filtered, counters |
| `test_keyboard_keymap.py` | 10 | Complete `usb_reporter.c` with a fake role getter: a 1P board sends the unchanged `W E D C X Z A Q` + `F1 F2 F3 Enter` bytes, a 2P board segatools' 2P numpad keys with the same function keys; on both boards `PB10` sends `3` (1P Select) and `PB11` keypad `*` (2P Select), both held both usages, never `F5`/`F6`; under a heartbeat only `Enter` passes on both, Select included; a role change between any two reads never mixes the two maps (8, with the unknown-case check); source checks that the role is set before USB starts, changes only on the way to the `0x1B` reset and is read once per report (2) |
| `test_led_button_command.py` | 12 | Real `LED_BUTTON` handler on the complete `led_state.c`: the four payload layouts (24, 25, 32, 56) render as before, every other length renders nothing and does not take host control |
| `test_legacy_ascii_echo.py` | 2 | The game's ASCII touch-panel init through the real parser and handler: every ratio/sensitivity echo lands on the CDC COM port, none on vendor HID (fails on v1.3.0 to v1.4.1) |
| `test_usb_stack.py` | 19 | Complete AL94 stack (`usbd_conf.c`, core, composite, five classes, HID interfaces) over a fake PCD HAL, enumerated like a host. Goldens (5): configuration, device, string and report descriptors and container ID, 1P and 2P. Layout rules (6): `wTotalLength`, interface count, endpoint numbers 1 to 7, EP2 the only type mix, opened endpoints match the descriptor, PMA buffers aligned, disjoint, clear of the buffer table and inside 1 KiB, the endpoint table in `usb-endpoints.md`. Endpoint requests (7): halt clear completes on every endpoint, halt round trip on `0x02`, class/vendor requests to an endpoint STALL, interface routing unchanged, `SET_FEATURE` / `CLEAR_FEATURE` / `GET_STATUS` for twelve missing endpoints (`0x03` to `0xFF`) are Request Errors when configured and when addressed (the fake HAL counts every endpoint number of 8 or more instead of masking it); a source check that no class acts on a halt clear or an endpoint request, which the composite's own answer to them relies on. CDC class OUT requests (1): `SET_LINE_CODING` (7 bytes) is still received, a data stage longer than 7 bytes (8 up to `0xFFFF`) is a Request Error instead of being received past the 512-byte `hcdc->data[]` |
| `test_usb_crs.py` | 5 | Real `MX_USB_PCD_Init()` / `HAL_PCD_MspInit()` against a recording RCC HAL: HSI48 locked to the USB SOF with the HAL defaults, CRS clock first; static wiring: every boot runs it, it sits in USER CODE, the driver is built, nothing else touches the CRS |
| `test_benchmark_cycles.py` | 1 | Source check: `benchmark_cycles64()` reads `DWT->CYCCNT` inside the critical section that extends it to 64 bits |
| `test_build_config.py` | 2 | CI Makefile and `.cproject` agree on float `printf` support; no float conversion is printed without it |
| `test_verify_firmware.py` | 6 | `scripts/verify_firmware.py` |
| `test_touch_trace.py` | 45 | The [touch trace](touch-trace.md). Complete `usb_reporter.c`, `capsense_core.c`, `input_snapshot.c`, `touch_trace.c` and the `0x2D` handler, driven one 1 ms pass at a time against a fake USB host. Without a lease, every endpoint's (pass, payload) sequence of a 10 s session (debug, RAW_34, benchmark, both CDC streams, a bus reset, a silent link, a link reset, a half-written sheet) equals the same fixture built from `662da98`; with a lease every non-trace report is unchanged, trace reports go only at 2 or 3 ms into the window and last in their pass, and a skipped poll after a 3 ms report delays but never changes mode 1. SOF-placed passes: the no-lease session is byte-identical to `662da98` too; a PSoC at 333 fps with 12-bit values is recorded whole, 90 % and more as FRAME_P, the trace in slots 2 to 4, STATUS at once when the game path changes; a host that polls inside the pass moves it once; FRAME_P at the edges of ABS12 and DELTA12 (shifts 0, 2 and 4, +2047 / -2048, the next value falling back to two reports); a lost report leaves the FRAME_P after it undecodable up to the next FRAME_A + FRAME_B, never wrong. Frames (both encodings), CFG, checkpoints, PUBLISH and STATUS against the algorithm's ground truth; the trace replayed through the real `capsense_check()` from every checkpoint (also after a sheet write that moves an active hold onto a standard channel, at 100 fps with a loss and at 500 fps, where a config write and a lease re-armed between two frames land while a loss is pending and no sync reason carries the loss; host arithmetic on both sides, so it proves the trace complete, not the image's rounding); lease rules, and a holder that dies or stops ends the stream within 3 s; watchdog and bus-reset accounting; `trace_seq` across refused submits; ports of the Affine_IO v1.1.2 and Hub parsers reject every trace kind. Capture fixture: ISR stamp, take-lock latch, simulator stamp. The monitor's lease frames, capture file and summary; source checks, and `update_version.ps1 -IdentityOnly` (what `build_firmware.ps1 -NoVersionUpdate` runs) renames the built source in a kept header; the size against `662da98`: flash within the measured size the owner set as its gate, RAM within 1.2 KB (skipped without `arm-none-eabi-gcc`) |
| `test_check_fma_operands.py` | 7 | S1 of the [touch trace](touch-trace.md#replay-identity), `scripts/check_fma_operands.py`: recorded disassembly of the baseline update edited into each variant (fused-baseline, fused-raw, unfused via `vmla`, the image's instructions with the two samples swapped, no update at all) is classified by operand role; `capsense_core.c` built with the Release flags is fused-baseline (skipped without the ARM toolchain); the CI build and `build_firmware.ps1` run the check |
| `test_capsense_replay.py` | 28 | The touch trace tool's native replay: `tests/native/capsense_replay.c` with the real `capsense_core.c` spliced in. Golden A/D and B/C/E sequences, every channel idling at 65000 without a touch (the A/D baseline is no longer capped at 60000), the [A/D idle baseline](#ad-idle-baseline-after-v172-beta1) (9: the fall unchanged, spikes leaving no offset and staying bounded between touches, recovery at one count per frame, a press after spikes needing the same raw as on a clean baseline, the slow follow inside the margin unchanged, no recovery while any channel is touched, at half a threshold and above or above the variance limit), the float emulation against an exact reference and a sweep of the whole input domain, a 288-byte checkpoint round trip (also a sheet change during a hold), the exact-name `--define` guard and the float rewrite guard; see the [tool's README](../tools/touch_trace/README.md) |
| `test_touch_trace_tool.py` | 57 | `tools/touch_trace` end to end on synthetic captures made by the firmware's rules: wire format (FRAME_P decode against a reference encoder, the chain after a lost report, trace formats 1 and 2), bench file, boot split, exact replay with resets, stale releases, config changes and a loss, divergence reports, the clock fit (drift, rx stamp glitches, device clock steps), tuned builds and what-ifs, the AquaMai loader and joins, the CLI |

`FW_TEST_REV=<git rev>` makes the harness read firmware source from that revision
instead of the working tree; the fixtures and tests stay current. Use it as the
negative control: a regression test that still passes on the pre-fix revision
proves nothing. Measured on this tree:

| `FW_TEST_REV` | File | Result |
|---|---|---|
| `v1.6.1` | `test_runtime_recovery.py` | 20 of 28 fail, among them the captured game frames ("captured frame 0: 0x32 Length 8") |
| `v1.6.2-beta.1` | `test_runtime_recovery.py` | 9 of 28 fail: ambiguous count, tie-break lock, two-state carry stream, two-content rolling stream, undecided frames, LED recovery count, no-op opcodes, captured game frames (same message), resync |
| `v1.6.2-beta.1` | `test_deadline_wrap.py` | 9 of the 18 older tests fail; the COM-port hold test fails in all 7 subtests (the hold does not exist there) |
| `v1.6.2-beta.1` | `test_usb_inflight_watchdog.py` | 7 fail, 2 error, of 17 |
| `v1.6.2-beta.1` | `test_usb_reporter_cdc_recovery.py` | 1 of 4 fails |
| `v1.6.2-beta.1` | `test_led_state_timeout.py` | 7 of 11 fail |
| `v1.6.2-beta.1` | `test_reset_guard.py`, `test_recovery_stats_command.py` | Mostly errors: the module and the handler do not exist there |
| `v1.6.2-beta.3` | `test_usb_stack.py` | 6 of 18 fail: halt clear (on `0x02` the status stage is queued, then EP0 STALLs), halt round trip, class request to an endpoint, the composite source check (no short-circuit there), and both missing-endpoint cases (with only the core fix reverted these two fail alone; each of the twelve addresses fails on its own, `0x08` and up also reach the HAL as endpoint 8 or more). Goldens and layout rules pass: the descriptors are unchanged |
| `v1.6.2-beta.3` | `test_usb_crs.py` | 3 of 5 fail: no CRS configured, nothing in USER CODE, no CRS user at all |
| `v1.7.0-beta.1` | `test_boot_request_marker.py` | All 5 fail: the clear does not exist there (bench: 0x25, HELLO inside the window, BOOT_APP, then SET_CONTROLLER_ROLE stayed in the bootloader) |
| `v1.7.2-beta.1` | `test_capsense_replay.py` | The 9 A/D idle baseline tests fail in `setUp` (their constant does not exist there), and the constants guard fails too. With the `setUp` check disabled, 6 of the 9 fail on behavior; the unchanged fall, the slow follow inside the margin and the unrecovered offset above the band pass on both, by design |
| `v1.6.2-beta.3` (`0c5a921`) | `test_keyboard_keymap.py` | 6 of 10 fail: the 2P keys, the 2P map after a heartbeat hold, the role-change case, both Select cases (`F5` on `PB10`) and the one-read source check. The 1P ring and `F1 F2 F3 Enter` case and the 1P heartbeat case pass: those bytes must not change |
| `v1.6.2-beta.3` (`0c5a921`) | `test_cdc_live_stream.py` | 4 of 15 fail: the `{HALT}` / `{RSET}` and handshake cases next to a vendor-HID heartbeat, the binary stream following the COM-port heartbeat, the debug-mode exit |
| `f939b4f~1` | `test_cdc_live_stream.py` | 9 of 15 fail: the four above, the three `{STAT}` cases and the COM-port reclaim case of the first fix, and the unknown-case check (it builds through case 0) |
| `v1.6.2-beta.3` (`0c5a921`) | `test_command_transport.py` | 12 of 20 fail: the 11 marked PRE-FIX FAIL (reply routing 3, focus frames 1, ack wait 2, debug guard 5) and the source check for the blind delays. With only the one-packet focus frame reverted, the focus case fails alone (an ack between floats and tail; without the early acks, a dropped tail after 7 frames); with only the guarded `EXIT_DEBUG_MODE` reverted, the late-exit case fails alone |
| `v1.6.2-beta.3` (`0c5a921`) | `test_deadline_wrap.py` | Only the COM-port hold test fails (7 subtests) |
| `v1.7.0-beta.2` (`662da98`) | `test_touch_trace.py` | 39 of 45 fail (34) or error (5); the two PowerShell version-script tests skip. Pass: the no-lease identity (it then compares the base with itself), the size gate (no delta) and the monitor's lease frames and capture file (they load the working-tree script) |
| `v1.7.1` (`da214eb`) | `test_usb_stack.py` | The CDC class OUT case fails (wLength 8 is armed for reception); the other 18 pass |
| `v1.7.1` (`da214eb`) | `test_capsense_replay.py` | The 65000 idle case fails (the A/D zones read as touched); the other 18 pass |
| `v1.7.1` (`da214eb`) | `test_benchmark_cycles.py` | Fails: the counter is read before the critical section |

In `test_usb_inflight_watchdog.py` only the tick-0 case fails behaviorally on the
old source. The old race sat between two loads in one expression and offers no
injection point, so the source-level tests carry that defect. The three CDC
orphan class-BUSY tests pass on the old source by design: that path's behavior
was kept, so they are coverage, shown to bite by mutating the source, not
regression tests. The same holds for the touch tests that guard delivery at lock,
the hint builds and the rejected rolling warm-start cure (touch cases 11 to 13).

`reset_guard.c` does not exist at either tag, so `FW_TEST_REV` cannot show the
reset-guard repair. Its `test_real_chain_*` cases were run against the
pre-repair file instead: the cause stayed `OTHER` and the count 0 on every boot,
and the watchdog was re-armed each time.

Host tests cannot show: real IWDG/LSI timing, retention of the record and its
armed marker across a reset and the bootloader, whether the installed bootloader
really clears the reset flags (read from its source; both outcomes are handled),
the USB peripheral's abort and flush behavior, DMA and interrupt latency, real
stack depth, or what the game sends to the LED board on this hardware (the
replayed capture was recorded against an emulator board). That is what the
checklist below is for.

## Hardware validation checklist

Flash through the bootloader (see [Home](index.md)). Read `GET_RECOVERY_STATS`
before and after every step and keep the raw replies with the notes.

**Baseline and soak**

- [ ] Cold boot through the bootloader: cause `OTHER` (0), fault reason 0,
      `consecutive_unhealthy` 0, flags `0x01` (watchdog running) within about 2 s
      of boot, all abort and recovery counters 0. `ambiguous_frame_count` may be
      non-zero on a sensor whose idle frames are ambiguous; note its value.
- [ ] Soak under real gameplay with fast LED/fade sequences, then with the RAW
      debug stream on. Watch `GET_RECOVERY_STATS` after the soak: all abort and
      recovery counters should stay 0 on a healthy setup, the cause must still be
      `OTHER` with count 0 (a silent watchdog or fault reset shows as 4 or 5 with
      a count), and `timeout_recovery_count` must never exceed `recovery_count`.
- [ ] During the soak, `0x18` shows no new UART/overrun/checksum errors and `0x29`
      no climbing `dropped_frames` (interrupt latency of the added PRIMASK
      sections, touch RX at the real frame rate).
- [ ] Cold-start each supported sensor protocol, hold/release all touch zones,
      disconnect/reconnect the sensor and USB, capture raw UART/USB counters
      around any failure.

**Reset guard**

- [ ] Confirm no watchdog reset during flash-config writes (a burst of settings
      writes), role swap, debug-mode exit, PSoC reset, USB unplug/replug and host
      sleep. After each, cause is `OTHER` with count 0, never `WATCHDOG`. A role
      swap resets with the watchdog armed: `WATCHDOG` there means the
      intentional-reset hook did not take effect.
- [ ] Clean resets behind the bootloader: a power cycle, the RESET command
      (`0x10`), a role change, and entering and leaving the Affine bootloader all
      give cause 0 (`OTHER`) with count 0. A cause of 1, 2 or 3 means reset flags
      reached the application, that is, the installed bootloader does not clear
      them; note it, the `RCC->CSR` path then applies.
- [ ] Accepted false positive: press NRST with the watchdog running (flags
      `0x01`): the next boot reports `WATCHDOG` (4) with count 1. Three presses,
      each within 60 s of the boot before it, give one safe-mode boot (flags bit 1
      set, bit 0 clear); one more press returns to a normal boot with cause
      `OTHER` and count 0. Never the bootloader.
- [ ] Hang one task (debugger, or a test build with a deliberate loop): reset
      after 3.7-4.3 s, next boot reports `WATCHDOG` with count 1. Shows the IWDG
      key sequence, LSI auto-start, that no RCC clock enable is needed, and that
      the armed marker survives the reset and the bootloader.
- [ ] Halt in the debugger for more than 5 s with the watchdog running: no reset
      (DBGMCU freeze bit).
- [ ] Force a HardFault (test build): next boot reports `FAULT`, reason 1, and
      PC/LR that match the map file. Repeat for a `configASSERT` and a task stack
      overflow if practical.
- [ ] One watchdog reset, more than 60 s of normal running, then another: the
      second boot reports `WATCHDOG` with count 1 again, not 2, and not `OTHER`
      (the healthy mark forgives the count but keeps the marker).
- [ ] Three watchdog resets less than 60 s apart: the next boot reports count 3
      with flags bit 1 set and bit 0 clear, and a hang is no longer reset. A RESET
      command, an NRST press or a power cycle returns to a normal boot with cause
      `OTHER` and count 0 (safe mode lasts one boot). Note how Windows and the
      game handle the re-enumerations.
- [ ] Three faults in a row: PC/LR are readable after the first and second, the
      third lands in the Affine bootloader, the board can be flashed from there,
      and the next application boot has count 0. Record whether the bootloader
      waits forever or times out back into the app.
- [ ] Record retention: the count and the armed marker survive
      `NVIC_SystemReset()`, a watchdog reset and a pass through the bootloader
      (`0x20007F10`; option bits CCMSRAM_RST and SRAM parity as implied by the
      `0x20007F00` marker). The classification behind the bootloader rests on
      this. Read the option bytes once and note IWDG_SW.
- [ ] With the watchdog running, enter the Affine bootloader and the ST DFU
      (`0x21`) and stay there for more than 10 s: no reset (a software-started
      IWDG must stop on system reset). Back in the application the cause is
      `OTHER` with count 0, not `WATCHDOG`.
- [ ] Read `uxTaskGetStackHighWaterMark` for all five tasks and the minimum-ever
      free heap after the soak. Twenty cold boots never report `MALLOC_FAILED`.

**USB**

- [ ] Strand an endpoint on purpose (stop the host reader of one HID interface,
      unplug/replug, hub port reset, host suspend/resume): the endpoint resumes,
      and the matching abort counter moves by one per strand, not continuously.
- [ ] Bus reset and re-enumeration leave every gate usable; `0x19` latency stats
      stay near 50 ms after a CDC recovery, never near the uptime.
- [ ] CRS, after a cold boot and after a jump from the Affine bootloader: with a
      debugger once enumerated, `CRS->CR` has CEN and AUTOTRIMEN set,
      `CRS->CFGR` selects the USB SOF (SYNCSRC = 2), and after clearing `CRS->ISR`
      through `CRS->ICR` it shows SYNCOKF again within a second with no ERRF.
      Note `CRS->CR` TRIM (it starts at 64) cold and after warming the board.
- [ ] Open and close the CDC COM port (game or terminal) under USBPcap: every
      `CLEAR_FEATURE(ENDPOINT_HALT)` on `0x02` or `0x84` completes, with no STALL
      on EP0. Note whether usbser sends them at all.

**Buttons**

- [ ] Press and release each ring key and each function pin: the first press and
      every release show on `0x82` with no added delay.
- [ ] Play a chart on the keys that rebound most, then read `0x2C`: the swallowed
      count rises and the delayed count stays small. Fast re-presses of one key
      all register.

**Touch trace**

Bench runs 2026-09-24 without a PSoC, on SIM images
(`build_firmware.ps1 -SimTouch`, 200 fps; `-SimFrameIntervalMs 30`, 33 fps;
`-SimFrameIntervalMs 3 -SimRawZeroBits 4`, the PSoC's ~333 fps and 12-bit
values); what they covered is noted in italics. Every item still needs a board
with a PSoC.

- [ ] `touch_hid_monitor.py --trace` for 30 minutes with no game: the summary
      shows no `trace_seq` or frame gaps, frame records at the PSoC's rate
      (about 317 per second, most of them ABS12 FRAME_P; note the share of
      DELTA12 and two-report frames, which depends on the resolution
      SmartSense picked), a STATUS each second with `mode1_deferred` near 0,
      and one SYNC frame at the start. *333 fps SIM, 12-bit values: no gaps,
      all 599,570 frames recorded, 98.4 % as FRAME_P, the tool replayed every
      frame and all 9,368 checkpoints exactly; `mode1_deferred` 8 and 11
      missed collections in 30 minutes.*
- [ ] Pass timing (no lease, no game): mode-1 part 1 comes one frame after
      part 0 and MI_01 at 1000 reports a second, with no 100 ms stretch at half
      rate; STATUS (with a lease) shows bit 0 of byte 61 set and position 0.
      Repeat on another PC or behind a hub. *Bench PC, 60 s each: v1.7.0-beta.2
      sent part 1 at 2 ms in 6.1 % of the frames and MI_01 at 984.9 per second,
      40 of 601 100 ms windows below 900; this image 0.01 % and 1000.4 per
      second, 1 window (the capture's start). The same after a 1P/2P round
      trip and a `RESET`.*
- [ ] `0x29` and `0x2C` read with no IO DLL, with and without a lease running:
      the same counters move at the same rate. *SIM: `not_ready_retry` about 7 %
      of frames either way, every other counter 0.*
- [ ] Setup A (Affine_IO v1.1.2 reading MI_05) with the monitor holding a lease:
      Affine's touch rate is unchanged, touch works in the game, STATUS keeps
      `mode1_deferred` at 0. Repeat with Affine_IO v1.2.0 (MI_01), with the game
      on the COM port, and with the Hub's touch view open. *SIM, no game: a
      second MI_05 reader (hidapi) next to the monitor received the identical
      11,291 trace reports and every mode-1 frame, so each handle gets its own
      copy; `bench_usb_transport.py` passes 14/14 under a lease.*
- [ ] Kill the monitor (Task Manager, no `op=0`): the mode-2 reports stop within
      3 s. *SIM: 2.6 s after the kill; a holder that stops refreshing: 3.06 s
      after its last write.*
- [ ] Unplug and replug the board during a capture: the capture continues after
      the replug with a new `boot_id` in STATUS and a new SYNC frame. *SIM, with
      `RESET` (`0x10`) instead of a replug: reopened after 2 s, new `boot_id`,
      two boot segments that both replay exactly.*
- [ ] A threshold or sheet write (`0x06`, `0x08`) during a capture: a CONFIG
      sync point (`sync_reason` 4) and an exact replay across it; the device
      clock steps back by the flash stall and the tool's clock fit splits there.
      *SIM: two `0x06` writes, replay exact with 2 config changes, each write
      cost about 21 ms of device clock and a 26 ms MI_05 pause, no mode-1 frame
      lost.*
- [ ] With no PSoC (normal image): a lease gives STATUS only, link flags 0 and
      no FRAME; AquaMai's source reports "link down". *Done.*

**Command transports**

- [ ] Game on COM3 with the Rust IO DLL loaded (setup C): capture COM3 through
      the game's start-up self-check. Only the `(....)` echoes until `{STAT}`, no
      `FF 01`; after a `{HALT}` the port stays quiet.
- [ ] A CDC IO DLL (C v0.1.4, AffineLab C v1.1.0) still reads the `FF 01`
      stream; the AffineLab DLL now logs the firmware version (its board-info
      request is answered on the COM port) instead of "unknown" after 3 s.
- [ ] `boot_test.py --app-jump`: the `FF 25 01 01 26` ack arrives on the COM
      port (the script's 32-byte read with a 1 s timeout sees it only as a
      disconnect today), the bootloader enumerates, and the Universals Hub's
      bootloader entry and reboot still get their ack over vendor HID.
- [ ] Universals Hub raw debug: refused (`ok=0`) while the game runs with an IO
      DLL, and while a direct-mode game reads COM3; works about 1 s after the
      game exits; starting the game while the view is open ends debug mode and
      the game gets its buttons and touch; closing the view after that still
      gets its ack and the button LEDs stay with the game.
- [ ] VOFA+ on the COM port, focus stream (`FF 09 00 08`), with no IO DLL:
      change the channel (`FF 0A 01 ch cs`) a dozen times. VOFA+ keeps six
      channels, shows no corrupted frame, and the curves never stall. The
      stream fills the CDC endpoint (one frame per packet per millisecond), so
      each ack costs one frame: `0x19` (sent from the Hub) should show the low
      drop count grow by at most one per ack.

**Keyboard HID**

- [ ] A 2P board in direct mode (no IO DLL) with NumLock on: every ring button
      reaches segatools' default 2P binding. With NumLock off: note that the
      ring buttons are dead and what the navigation keys do to the game window.
      A 1P board sends the same ring and test/service/coin/card keys as before.
- [ ] Direct mode, each board: `PB10` is Select for player 1 and `PB11` for
      player 2 in the game, with NumLock on and off (keypad `*` does not depend
      on it). With an IO DLL running, neither key reaches the PC.

**Deadlines**

- [ ] With a debugger, set `uwTick` just below `0x80000000` and below `0xFFFFFFFF`
      and run across each: CDC live stream keeps running, normal key mapping
      returns 300 ms after the last heartbeat. Expect one-off timeouts caused by
      the tick jump itself (for example one USB abort). Otherwise this needs a
      25-day soak.
- [ ] CDC `AUTO_SCAN` pauses for about 30 ms around a benchmark command and
      resumes; heartbeat at the game's normal rate never lets key mapping flicker.

**LED board UART and WS2812**

- [ ] Capture USART1 from the real game through boot and play: every `0xE0`
      inside a frame is escaped; `0x32` arrives with Length 8 and the buttons
      light; note which of `0x11`, `0x3F`, `0x82`, `0xFD` are sent, with which
      Length and payload, and the Length of `0x31`, `0x7B`, `0x7D`, `0x7E` and
      `0xF2` if they occur; no reply carries `0x03` or `0x04`; the game accepts
      the empty `SetTimeout` reply; the game does not expect silence after
      `SetBootMode`.
- [ ] `LED_CONFIG` under host control: with the game (or `LED_BUTTON`) holding the
      LEDs, change the host timeout from 0 to 2000 ms. The reply shows `remaining`
      near 2000, the LEDs hold for 2 s and then return to the local mode, not at
      once. Repeat from 2000 to 5000 ms.
- [ ] Disturb the LED UART mid-traffic (unplug/replug, short burst of noise): the
      first complete frame afterwards is answered; note how fast the game retries
      a dropped frame. This is the only test of the real framing/overrun error
      path and the 4-slot RX queue.
- [ ] If any WS2812 counter moves: note which one and its rate, whether the strip
      flickers or latches partial frames, whether buttons (3 ms scan) and touch RX
      stay clean while it climbs, and whether refresh really resumes after a
      genuine DMA fault.

**A/D idle baseline**

- [ ] On a unit that showed the outer ring's idle values climbing, play a few
      songs and keep the Universals Hub touch view open between them: A/D idle
      values stay near those of B/C/E (display 2 to about 10), not tens or
      more. A RAW_34 capture before and after (`tools/mai_touch_analysis`)
      tells whether the raw itself moved.
- [ ] Hold a hand still a few millimetres over an A zone, touching nothing,
      for 20 s: its idle value shrinks by one count per PSoC frame (the
      baseline follows the hover) and the baseline never gets more than half a
      threshold above the true idle level. After the hand is gone a light tap
      on that zone registers as before within about a third of a second.

**Touch tie-break**

- [ ] On the affected unit, capture raw UART4 frames: checksum protocol, bytes 0-1
      `00 00`, payload legacy-plausible. Cold boot without touching and time the
      lock (link LED solid, protocol 1 in `0x18` and in Touch HID byte 14,
      `link_protocol`); if it stays offline until touched, record that. Check the
      touch baseline and game behavior after a late lock.
- [ ] Legacy sensor: 20 cold starts always lock legacy, `ambiguous_frame_count`
      stays small. Note how byte 69 behaves in the capture. If the last channel
      idles on a byte boundary (raw low byte `0x00`/`0xFF`), it must still lock
      legacy and never protocol 1.
- [ ] Checksum sensor with a dead channel 0: disturb the link during the first
      second (cable wiggle, a bit error). After the lock no zone is stuck
      touched.
- [ ] Any sensor in an auto build: the first touch report arrives with the lock,
      the raw debug stream reads zeros until then, and the link LED timing is
      unchanged.
- [ ] Rolling-checksum sensor: sensor reconnect and PSoC reset relock every time
      (the reset line must zero the sensor's running checksum). With a dead
      channel 0 it is expected to mis-lock as legacy at power-up (known
      limitation); use the hint-1 build.

**Build**

- [ ] Shipped flash and RAM figures read from the CI log, not the local build
      (see [Publishing test firmware](releasing.md)). The non-publishing CI run is
      also the only Linux build of the new fixtures.
