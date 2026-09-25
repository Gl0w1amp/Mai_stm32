# Touch Trace

The touch trace records what the touch pipeline saw and decided while a game is
being played: every raw PSoC frame the firmware consumed, the touch bits it
published, when it received and sent them, the configuration it ran under, and
now and then the complete state of the touch algorithm. A host tool can then
replay the firmware's decision bit for bit and try other thresholds or
algorithms on the same input.

It exists because the only other raw path, the RAW_34 debug stream
(`TO_DEBUG_MODE` `mode=1`), stops the reports the game reads. The trace leaves
them alone:

- it is sent on the touch HID collection (MI_05, EP `0x86`) as reports with
  `mode = 0x02`, in slots of the 5 ms touch window that the touch-strength
  stream (`mode = 0x01`) leaves idle, and after every other IN submit of the same
  UsbTx pass;
- nothing changes on MI_01, vendor HID, CDC or the keyboard, and the mode-1
  bytes and timing stay the same when the host collects every IN transfer in
  time;
- without a lease every endpoint sends exactly the bytes firmware v1.7.0-beta.2
  sent, in the same passes (`tests/test_touch_trace.py` compares the two byte
  for byte). The passes themselves now sit at a fixed point of each USB frame
  ([Pass timing](usb-endpoints.md#pass-timing)).

A real PSoC scans continuously, as fast as its UART carries the 70-byte frames:
about 317 frames per second. Most frames go as one report (FRAME_P), so the
trace records every one of them.

A trace is only recorded while a host holds a **lease** (command `0x2D`, vendor
HID only). Two hosts use it: `scripts/touch_hid_monitor.py --trace` on the bench,
and AquaMai's `[Utils.InputTrace]` during play, which merges it with what the
game expected and received.

**Hosts MUST dispatch MI_05 reports on byte 2 (`mode`).** Released readers do:
Affine_IO v1.1.2, the Universals Hub and CurvaMods reject every trace report
(byte 2 is `0x02`), and Affine_IO v1.2.0 does not open MI_05. Trace readers then
dispatch on byte 3 (`kind`) before anything else: a FRAME_P has none of the
common header after byte 4.

## Lease: command `0x2D`

```
FF 2D 02 <op> <checkpoint period> <checksum>
```

The host writes it to the vendor collection (usage page `0xFFCA`, usage
`0x0002`) as a 65-byte output report: `00 FF 2D 02 op p cs` and zeros. The
firmware never replies (Affine_IO scans every vendor IN report for its own
frames); support shows as mode-2 reports on MI_05, a STATUS report first.

| Frame | op | Effect |
|---|---|---|
| `FF 2D 02 01 40 6F` | 1 | Start or refresh the lease; checkpoint every 64 recorded frames |
| `FF 2D 02 02 40 70` | 2 | The same plus a resync: a sync point on the next frame, STATUS now. For a host that starts reading while a lease may already run |
| `FF 2D 02 00 00 2E` | 0 | Stop (tools only) |

- Only on vendor HID: a lease command on the COM port is ignored, because the
  port may belong to the game. A payload shorter than 2 bytes or another op is
  ignored.
- It touches nothing else: no heartbeat, no debug mode, no touch scan flag, no
  LED mode, no queue.
- The lease lasts 3 s after the last refresh; hosts refresh every second. Start
  and refresh are the same command, so a host heals the lease after an MCU
  reset without knowing about it. All hosts share one lease: a stop ends it for
  every holder until the next refresh.
- Checkpoint period: `p > 0` asks for a checkpoint every `p` recorded frames
  (values below 16 count as 16), `p = 0` for none besides sync points. Of the
  holders refreshing within 3 s the smallest non-zero value wins, so two holders
  never flip the cadence.
- Each lease start increments `lease_epoch`. The first lease of a boot draws a
  `boot_id` (FNV-1a of the MCU UID, the tick and two timer counts), kept until
  the next reset.
- Firmware without the trace ignores `0x2D` like any unknown command.

## Reports

64-byte input reports, report ID `0x31`, little-endian.

### Common header

Every kind but FRAME_P:

| Off | Size | Field |
|---|---|---|
| 0 | 1 | report ID `0x31` |
| 1 | 1 | `0x01` |
| 2 | 1 | mode `0x02` |
| 3 | 1 | kind (below) |
| 4 | 1 | `trace_seq`: +1 per report accepted by the endpoint, all kinds (FRAME_P included). A gap is a lost report |
| 5 | 1 | `0x00` |
| 6 | 1 | trace format `0x02` (`0x01` before FRAME_P: no FRAME_P, STATUS bytes 60..63 zero) |
| 7 | 1 | `0x00` |
| 8 | 4 | `frame_seq`: frames published since boot (the first is 1), leased or not. FRAME: this frame; CFG: the frame the configuration was recorded with; CHECKPOINT: the state after this frame; PUBLISH and STATUS: the latest frame |
| 12 | 4 | `send_us`: device microseconds right before the submit |

| Kind | Name | When |
|---|---|---|
| bit 7 set | FRAME_P | a recorded frame in one report, when it continues the previous one (below) |
| `0x10`, `0x11` | FRAME_A, FRAME_B | every other recorded frame |
| `0x12` | PUBLISH | every touch publish without a frame (link went offline, link reset) |
| `0x20`..`0x24` | CFG_ID, CFG_SHEET, CFG_THR_A, CFG_THR_B, CFG_CONST | at sync points, and every 256 recorded frames |
| `0x28` | STATUS | at lease start and resync, when the game path changes, and every second |
| `0x30`..`0x35` | CHECKPOINT parts 0..5 | at sync points, after a loss, and every checkpoint period |

### FRAME_A (`0x10`) and FRAME_B (`0x11`)

FRAME_A bytes 16..63: `Touch.channel_raw[0..23]`, u16, in physical channel
order: exactly what `capsense_check()` consumed.

| Off | Size | FRAME_B field |
|---|---|---|
| 16 | 20 | `Touch.channel_raw[24..33]` |
| 36 | 4 | `rx_us`: when the UART4 interrupt accepted the frame (or the simulator made it) |
| 40 | 5 | touch bits after this frame, logical order, bit `i % 8` of byte `i / 8` |
| 45 | 2 | `publish_delay_us`: `rx_us` to the end of the game-facing publish, saturating |
| 47 | 1 | `reset_epoch`: +1 per full reset of the touch state (boot, link reset) |
| 48 | 1 | `stale_epoch`: +1 when the stale-link handler released a contact |
| 49 | 1 | `config_epoch`: +1 when the thresholds or the sheet changed |
| 50 | 1 | flags (below) |
| 51 | 2 | low 16 bits of the PSoC frame counter at the take |
| 53 | 4 | `snapshot_seq` of this frame's publish (u32); see [Joining mode 1](#joining-mode-1) |
| 57 | 1 | game path (below), when sent |
| 58 | 1 | `lease_epoch` |
| 59 | 2 | `boot_id`, low 16 bits |
| 61 | 1 | `pub_epoch`: publishes without a frame so far, leased or not |
| 62 | 2 | `USB->FNR & 0x3FFF` when sent: frame number (bits 0-10), lost SOFs (11-12), locked (13) |

| Flag bit | Meaning |
|---|---|
| 0-1 | capsense protocol version |
| 2 | LEASE_FIRST: the sync point of a lease start |
| 3 | CFG_PRECEDES: a CFG set of this frame came right before |
| 4 | CKPT_AFTER: a checkpoint of the state after this frame exists |
| 5 | RECORDS_LOST: frames went unrecorded since the previous recorded one |
| 6 | SYNC: CFG set and checkpoint of this frame (lease start, resync, config change) |
| 7 | SIM: a simulated frame |

| Game path bit | Meaning |
|---|---|
| 0 | debug mode on |
| 1 | RAW_34 debug stream on |
| 2 | heartbeat within 300 ms (any transport) |
| 3 | touch scan on (`{STAT}`) |
| 4 | benchmark quiet period |
| 5 | heartbeat on the COM port within 300 ms |

### FRAME_P (kind bit 7): one frame in one report

FRAME_A + FRAME_B take two of the 600 trace slots a second, and a PSoC sends
about 317 frames a second. A FRAME_P carries the same frame in one report: the
34 raw values as 12-bit fields, and the rest as steps from the previous frame
record, which it continues.

| Off | Size | Field |
|---|---|---|
| 0..2 | 3 | `31 01 02` |
| 3 | 1 | kind `0x80 \| enc << 6 \| shift << 3 \| t33 << 1 \| t32`; bit 2 is 0 |
| 4 | 1 | `trace_seq` |
| 5 | 1 | `frame_seq & 0xFF` (the previous frame record's + 1) |
| 6 | 1 | `snapshot_seq` minus the previous frame record's (1..255) |
| 7 | 2 | `rx_us` minus the previous frame record's (u16) |
| 9 | 4 | touch bits of logical 0..31 (FRAME_B bytes 40..43) |
| 13 | 51 | 34 12-bit fields `f[c]`, physical order, 17 groups of 3 bytes |

- `t32`, `t33`: the touch bits of logical 32 and 33 (FRAME_B byte 44).
- Group k (bytes `13 + 3k` .. `15 + 3k`) holds `f[2k]` and `f[2k + 1]`:
  `b0 = f[2k] & 0xFF`, `b1 = f[2k] >> 8 | (f[2k + 1] & 0x0F) << 4`,
  `b2 = f[2k + 1] >> 4`.
- `enc` 0, ABS12: `raw[c] = f[c] << shift`.
- `enc` 1, DELTA12: `raw[c] = prev_raw[c] + (sext12(f[c]) << shift)` (mod
  2^16), `prev_raw` being the previous frame record's values.
- `shift` is 0..4: the largest that every value (for DELTA12 every previous
  value too) is a multiple of, at most 4. A PSoC channel scanned at 12 bits
  arrives shifted left by 4, so its frames are ABS12 with shift 4; the PSoC's
  SmartSense picks the resolution at run time, so other shifts and DELTA12
  occur.

The firmware writes FRAME_P instead of FRAME_A + FRAME_B when the frame is
plain (no LEASE_FIRST, CFG_PRECEDES, CKPT_AFTER, RECORDS_LOST or SYNC), the
previous frame has a frame record, nothing a FRAME_B carries over changed
(`reset_epoch`, `stale_epoch`, `config_epoch`, `pub_epoch`, `lease_epoch`,
protocol, SIM), the PSoC frame counter moved by exactly one, the two steps fit
their bytes, and the values fit ABS12 or, failing that, DELTA12. Both
encodings are lossless; a frame that fits neither goes as FRAME_A + FRAME_B.

A reader expands a FRAME_P into the FRAME_B fields: `frame_seq`, `rx_us`,
`snapshot_seq` and the PSoC frame counter step on from the previous frame
record, the epochs, `boot_id` and flags bits 0-1 and 7 carry over, the other
flags are 0, and the game path is the latest one a FRAME_B or STATUS carried
(a change sends a STATUS at once). `send_us`, the publish delay and the USB
frame number are not on the wire. A FRAME_P decodes only when the frame record
before it did: a lost report that held it (a `trace_seq` gap) leaves the
FRAME_P reports after it undecodable up to the next FRAME_A + FRAME_B, at most
one checkpoint period away. `tools/touch_trace` also refuses a FRAME_P after a
long silence of the host, where the 8-bit `frame_seq` could match by chance.

### PUBLISH (`0x12`)

| Off | Field |
|---|---|
| 16 | reason: 1 = the link went offline (a contact may or may not have been released), 2 = link reset |
| 17 | `pub_epoch` after this publish |
| 18 | `snapshot_seq` of this publish (u32); see [Joining mode 1](#joining-mode-1) |
| 22 | touch bits after it (5 bytes) |
| 27 | device us after it (u32) |
| 31, 32 | `reset_epoch`, `stale_epoch` |

A publish without a frame changes no algorithm state that the next frame's
epochs do not show, so it is no sync point. A marker that did not fit is counted
(STATUS `publish_marker_drop`) and shows as a `pub_epoch` step without its
record.

### Joining mode 1

Touch and button publishes take their `snapshot_seq` from one counter, and the
buttons publish every 3 ms, so the `snapshot_seq` in a mode-1 report (bytes
57..60) is usually a button publish's, not the touch publish's it carries. Do
not join on equality. The mode-1 reports that carry the touch data of a FRAME_B
or PUBLISH are those whose `snapshot_seq` is at least the record's and below
that of the next touch publish (the next FRAME_B or PUBLISH, ordered by
`snapshot_seq`, compared modulo 2^32). The range is exact only when that next
publish was recorded. After a lost record (RECORDS_LOST, a `frame_seq` gap, a
`pub_epoch` step without its PUBLISH) the range runs to the next record that is
present, so it also holds the mode-1 reports of the unrecorded publishes in
between.

### CFG records

| Kind | Bytes 16..63 |
|---|---|
| `0x20` CFG_ID | 16..23 git hash (8 ASCII); 24..26 version major, minor, patch; 27 id flags; 28..31 CRC32 of the image (`0` = not patched by `patch_firmware.py`); 32..35 `FW_ALGO_HASH`; 36..39 `boot_id`; 40..63 `0` (before the 144-byte trim, format 1 and the first format-2 builds: the version string, NUL-padded, display only) |
| `0x21` CFG_SHEET | 16..49 `touch_sheet[34]` (logical to physical); 50 `config_epoch`; 51 `lease_epoch`; 52 sync reason; 53 capsense protocol; 54 legacy payload offset; 55 `CAPSENSE_UART_PROTOCOL_HINT` |
| `0x22` CFG_THR_A | `touch_threshold[0..23]`, u16, logical |
| `0x23` CFG_THR_B | 16..35 `touch_threshold[24..33]`; 36 `config_epoch` |
| `0x24` CFG_CONST | 24 u16: the algorithm constants of `capsense_internal.h`, in the order of `TOUCH_TRACE_CONST_LIST` in `touch_trace.c` (`CAPSENSE_BASELINE_VARIANCE_A` ... `CAPSENSE_LINK_STALE_RELEASE_MS`) |

Id flags: bit 0 the tree was dirty, bit 1 SIM build, bit 2 `FW_ALGO_HASH`
present, bit 3 version string truncated (only firmware that still sent the
string), bit 4 dirty flag present.
`FW_ALGO_HASH` is the first 8 hex digits of `git hash-object
Core/Src/capsense_core.c` at build time (`scripts/update_version.ps1`, the CI
version step); it names the algorithm source even of a dirty build.
`build_firmware.ps1 -NoVersionUpdate` keeps the version, git hash and build
time but still rewrites `FW_ALGO_HASH` and `FW_DIRTY` (`update_version.ps1
-IdentityOnly`), and counts the build as dirty when the kept header names
another commit than the one built. A CubeIDE build compiles whatever
`app_version.h` holds: an older header lacks the two values and the flags say
so, but one left over from another build names a source this image may not
have. So a replay trusts `FW_ALGO_HASH` only when it resolves to a blob of
`capsense_core.c` in the repository.

Sync reason: bit 0 lease start, bit 1 resync (`op=2`), bit 2 config change;
`0` for the periodic CFG. Bits 3..7 are never set. A loss is never a reason:
when a sync point comes while a loss still waits for its resumption, its frame
carries RECORDS_LOST instead.

### CHECKPOINT (`0x30` + k)

The state after frame `frame_seq`, 288 bytes, 48 per part (part k at offsets
16..63 carries payload bytes `48k .. 48k + 47`):

| Payload off | Size | Field |
|---|---|---|
| 0 | 68 | `capsense_baseline[34]`, physical |
| 68 | 68 | `capsense_freeze[34]`, physical, all 34 (after a sheet change a hold can read any of them) |
| 136 | 144 | 16 hold machines x 9 bytes: state, enter confirm, release confirm, rearm confirm, baseline cooldown, duration (u16), peak envelope (u16) |
| 280 | 5 | touch bits |
| 285 | 3 | `reset_epoch`, `stale_epoch`, `config_epoch` |

Bytes 0..286 come from `capsense_trace_export_state()` in `capsense_core.c`.

From the A/D release tail on (`CAPSENSE_REARM_TAIL`), bit 7 of a hold's rearm
confirm byte is the tail flag and its low bits are the inhibit frames; while
the flag is set on an idle hold, the peak envelope holds the lowest delta
since the release (the debug stream's release level shows that value).

### STATUS (`0x28`)

| Off | Field |
|---|---|
| 16 | uptime ms (u32) |
| 20 | PSoC frames accepted (u32) |
| 24 | `ring_drop_total` (u16) |
| 26 | `trace_abort_total`: trace reports lost to the in-flight watchdog or a bus reset |
| 28 | `mode1_deferred_total`: a mode-1 part waited for a trace report |
| 30 | `mode1_stale_after_trace`: a mode-1 frame went stale behind a trace report |
| 32 | `ckpt_skipped_total` |
| 34 | `frames_suppressed_total` |
| 36, 38, 40 | MI_05 stale drops, watchdog aborts, dropped frames (low 16 bits, mode 1 only) |
| 42 | `boot_id` (u32) |
| 46 | `snapshot_seq` of the last touch publish (u32) |
| 50..54 | `reset_epoch`, `stale_epoch`, `pub_epoch`, `config_epoch`, `lease_epoch` |
| 55 | checkpoint period in effect |
| 56 | ring high-water mark (0..8) |
| 57 | 1 = a sync point or a loss resumption is pending |
| 58 | `publish_marker_drop` (u8) |
| 59 | link: bit 0 online, bit 1 protocol locked |
| 60 | game path now (bits as FRAME_B byte 57) |
| 61 | bit 0: sent from a SOF-placed UsbTx pass; bits 1-2: pass position (0: 800 us, 1: 133 us, 2: 467 us after SOF) |
| 62 | missed collections (u16): SOF-placed passes that found MI_05 or MI_01 still holding what the previous pass submitted |

STATUS goes out even while the PSoC link is down, so a dead link is told apart
from a firmware without the trace. Bytes 60..63 exist from trace format 2 on.

## Recording rules

The records are built in Touch_Task right after the game-facing publish of each
frame, into a ring of 8 reports, plus one staging buffer for a checkpoint.
Command_Task, the only writer of the thresholds and the sheet, cannot run inside
that pass, so a CFG describes exactly the configuration that frame used.

- **Sync point.** After a lease start, a resync or a config change, nothing is
  recorded until a CFG set and a checkpoint of the same frame fit (5 free ring
  slots, staging free); that frame's records follow with SYNC. If they no
  longer fit after the CFG set, that frame's own records are skipped: its
  checkpoint covers it, and the next frame follows with no flag. A frame_seq
  gap that contains the frame of a CFG set is therefore not a loss: it holds
  the frames held back for the sync point and the sync frame itself. No frame
  is ever recorded under an unrecorded configuration.
- **Loss.** A frame that finds no free slot, or one free slot and no FRAME_P
  that encodes it, is dropped (`ring_drop_total`); with one slot the periodic
  CFG and checkpoint wait for the next frame. Recording resumes at the first
  frame where 2 slots and the staging are free, with a checkpoint of that frame
  (RECORDS_LOST, CKPT_AFTER): its configuration is the recorded one, a change
  would have raised a sync point. Frames in between count as suppressed. A
  config change, a resync or a new lease before that frame makes it a full sync
  point instead, with RECORDS_LOST.
- **Periodic.** A CFG set every 256 recorded frames (when 7 slots are free); a
  checkpoint every checkpoint period (skipped and counted while the staging is
  still being sent).
- So every recorded span starts at a checkpoint, and a replay from it must
  reproduce every touch bit and every later checkpoint.

UsbTx_Task sends STATUS when due, then the checkpoint parts while the ring is
less than half full, then the ring. Trace reports take the slots of the 5 ms
window after part 0 (slot 0) and part 1 (slot 1):

- SOF-placed passes (the normal case, see
  [Pass timing](usb-endpoints.md#pass-timing)): slots 2, 3 and 4, each whenever
  anything is waiting, 600 reports per second. What a pass submits is collected
  before the next pass, so a trace report never holds up mode 1; only a poll the
  host itself skips right after slot 4 delays the next part 0, by one frame
  (STATUS `mode1_deferred_total`).
- Millisecond passes (no SOF): slot 2 whenever anything is waiting and slot 3
  when 3 or more are, as before.

A PSoC at about 317 frames per second then needs about 360 reports a second:
one per frame, plus a FRAME_A + FRAME_B and a six-part checkpoint every
checkpoint period and a CFG set every 256 frames. Bench, SIM image at 333 fps
with 12-bit values (`-SimFrameIntervalMs 3 -SimRawZeroBits 4`), 30 minutes:
377 trace reports a second, all 599,570 frames recorded (98.4 % as FRAME_P),
no `trace_seq` gap, no loss, replayed exactly with all 9,368 checkpoints; mode
1 at 400 reports and MI_01 at 1000 reports a second. STATUS counted 11 missed
collections and 8 deferred mode-1 parts in the 30 minutes: polls the host
skipped. In the host model a PSoC at 500 fps on millisecond
passes still overloads the trace, which records what fits (53 % of the frames)
and every recorded span stays replayable.

**Host phase bands (before SOF-placed passes).** UsbTx_Task used to run on the
1 ms RTOS tick, clocked by the HSI16 RC oscillator (no crystal) that runs 600
to 960 ppm off the host's frames on the bench board. The pass slid across the
host's poll once every ~1.3 s, and for 60 to 265 ms each time (median 80 ms)
the host collected each report only after the next pass had looked: mode-1
part 1 went at 2 ms instead of 1 (about 7 % of the frames), MI_01 lost every
other slot, and the trace got no slot at all. SIM image at 33 fps for 30
minutes: 26 losses, 34 of 59,955 frames not recorded; at 200 fps about 92 % of
the frames recorded. The passes now follow the host's frames, and the bands
are gone.

## Timing

`rx_us`, `send_us` and PUBLISH times are device microseconds: the HAL tick times
1000 plus TIM2's count (TIM2 is the 1 MHz timebase). They wrap every 71.6
minutes. The clock is the HSI16 RC oscillator: fit offset and slope per
`boot_id`, against the host's receive times. A CPU stall of more than a
millisecond loses HAL ticks, so the device clock steps back by the stall: on
the bench board each settings flash write (`0x06`, `0x08`) cost about 21 ms,
so the fit must also split at such steps. A stamp taken by the UART4
interrupt while the tick interrupt has cleared its flag but not yet counted is
1000 us early; correct isolated -1000 us steps. The frame number in FRAME_B
bytes 62..63 gives a second clock (the host's USB frames) where bit 13 is set
and bits 11-12 are clear. A FRAME_P has no send time: the fit uses the reports
that carry `send_us` (FRAME_A/B, CFG, CHECKPOINT, STATUS, PUBLISH), a few dozen
a second at a PSoC's rate.

## Replay identity

A replay reproduces the firmware's bits only with the same algorithm source,
the same constants and the same rounding. CFG_ID names the source
(`FW_ALGO_HASH`, git hash, CRC) and CFG_CONST the constants.

The rounding comes from the compiler. The baseline update in `capsense_core.c`,
`(capsense_baseline[channel] * 0.8f) + (raw * 0.2f)`, is contracted by GCC
(`-std=gnu18`) into `vmul` raw x 0.2f (rounded), then `vfma` adding baseline x
0.8f with one rounding, then `vcvt.u32`: "fused-baseline". Fusing the other
product, or neither, stores a different u16 for some inputs, and that
difference feeds every later decision. A host build of `capsense_core.c`
rounds both products separately, so the offline replay emulates
fused-baseline (`tools/touch_trace`).

`scripts/check_fma_operands.py` (S1) makes sure the image really does that. It
follows the registers in the disassembly, from the literal-pool loads of
`capsense_baseline`, `Touch` and the two constants, to the `vcvt.u32` stored
back into the baseline. The CI build and `scripts/build_firmware.ps1` run it on
every image and fail when an update is anything but fused-baseline. The host
fixture's replay (`tests/test_touch_trace.py`) runs the host's arithmetic on
both sides: it proves the trace carries everything the algorithm reads, not the
image's rounding.

## Bench capture: `touch_hid_monitor.py --trace`

```powershell
py scripts\touch_hid_monitor.py --trace bench.mtrc.gz --duration 1800
```

Opens MI_05 and the vendor collection (shared, no exclusive access), sends
`op=2` once and `op=1` every second from its own thread, records every MI_05
report, prints a line per second (report kinds, `trace_seq` and frame gaps, the
last STATUS) and sends `op=0` on exit. `--trace-period N` sets the checkpoint
period (default 64). The plain monitor view ignores mode-2 reports.

File format (gzip):

| Part | Content |
|---|---|
| magic | `MAITRC01` |
| u32 | header length |
| header | UTF-8 JSON: `format` (1), `clock` (`perf_counter_ns`), `created_utc` (to the minute), `vid`, `pid`, `serial_hash`, `board_info`, `notes` (lease activity, errors) |
| records | until the end: u64 host time ns (`time.perf_counter_ns()` right after the read returned), u16 length, the report (report ID first) |

## What a shared trace contains

A firmware trace holds: the raw capacitance of the 34 channels at every recorded
frame, the touch decisions and their timing, the thresholds and sheet, the
firmware version, git hash, build CRC and algorithm hash, and `boot_id`, a
32-bit hash of the MCU unique ID mixed with boot timing (it does not reveal the
UID). A bench capture adds the capture time rounded to the minute, the USB
VID/PID and a 16-hex-digit SHA-256 prefix of the board's USB serial string. It
holds no host names, paths or user data. AquaMai's per-song traces add what the
game expected and received; see the `[Utils.InputTrace]` description there.

## Cost

About 4.5 KB of flash on top of v1.7.0-beta.2 (4490 bytes in the objects it
touches): 3.3 KB for the trace, 750 bytes for FRAME_P and 580 for the
SOF-placed passes (`usb_sof_sync.c` and the pass clock in `usb_reporter.c`),
less 144 bytes of trimming. About 1.1 KB of RAM (a ring of 8 reports, the checkpoint
staging, one report buffer and the previous frame for DELTA12); no heap, no
USB packet memory, no descriptor change. Touch_Task spends a few microseconds
per frame after the publish; UsbTx_Task one or two per trace report, at the end
of its pass. Building with `TOUCH_TRACE_ENABLE=0` removes the trace, `0x2D`
included; `USB_SOF_SYNC_ENABLE=0` brings back the 1 ms passes.

The design gated the trace at 2.8 KB of flash and 1.2 KB of RAM. RAM is within
it. For flash the owner chose the measured size over cutting diagnostics
(2026-09-24): over 20 KB of the 92 KB application area stay free (about 23 KB
with the local toolchain, some 1.6 KB less with CI's).
`tests/test_touch_trace.py` fails on any growth past it.

## Source and tests

- `Core/Src/touch_trace.c`, `Core/Inc/touch_trace.h`: lease, recording rules,
  FRAME_P, ring, STATUS.
- `Core/Src/usb_reporter.c`: the pass clock, the slot decision and the submit
  at the end of the pass; the accounting that keeps trace reports out of the
  mode-1 statistics (`0x29`, `0x2C`).
- `Core/Src/usb_sof_sync.c`: SOF-placed UsbTx passes.
- `Core/Src/capsense_core.c` (epochs, `capsense_trace_export_state()`),
  `capsense_uart.c` (receive stamp, latch at the take), `capsense_sim.c`,
  `input_snapshot.c`, `app_freertos.c` (the two hooks after the publishes).
- `scripts/check_fma_operands.py`: S1, see [Replay identity](#replay-identity).
- `tools/touch_trace/`: the offline tool that validates a capture (bench file
  or AquaMai session), replays `capsense_core.c` bit for bit, fits the clocks,
  joins the game side and runs what-ifs; see its
  [README](../tools/touch_trace/README.md).
- `tests/test_touch_trace.py`, `tests/test_check_fma_operands.py`: see [Runtime
  recovery, host tests](runtime-recovery.md#host-tests);
  `tests/test_capsense_replay.py`, `tests/test_touch_trace_tool.py`: the tool.
