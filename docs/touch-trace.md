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
- without a lease every endpoint sends exactly what firmware v1.7.0-beta.2 sent
  (`tests/test_touch_trace.py` compares the two byte for byte).

A trace is only recorded while a host holds a **lease** (command `0x2D`, vendor
HID only). Two hosts use it: `scripts/touch_hid_monitor.py --trace` on the bench,
and AquaMai's `[Utils.InputTrace]` during play, which merges it with what the
game expected and received.

**Hosts MUST dispatch MI_05 reports on byte 2 (`mode`).** Released readers do:
Affine_IO v1.1.2 and the Universals Hub reject every trace report (byte 2 is
`0x02`; bytes 5 and 7 are `0x00`), and Affine_IO v1.2.0 does not open MI_05.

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

| Off | Size | Field |
|---|---|---|
| 0 | 1 | report ID `0x31` |
| 1 | 1 | `0x01` |
| 2 | 1 | mode `0x02` |
| 3 | 1 | kind (below) |
| 4 | 1 | `trace_seq`: +1 per report accepted by the endpoint, all kinds. A gap is a lost report |
| 5 | 1 | `0x00` |
| 6 | 1 | trace format `0x01` |
| 7 | 1 | `0x00` |
| 8 | 4 | `frame_seq`: frames published since boot (the first is 1), leased or not. FRAME: this frame; CFG: the frame the configuration was recorded with; CHECKPOINT: the state after this frame; PUBLISH and STATUS: the latest frame |
| 12 | 4 | `send_us`: device microseconds right before the submit |

| Kind | Name | When |
|---|---|---|
| `0x10`, `0x11` | FRAME_A, FRAME_B | every recorded frame |
| `0x12` | PUBLISH | every touch publish without a frame (link went offline, link reset) |
| `0x20`..`0x24` | CFG_ID, CFG_SHEET, CFG_THR_A, CFG_THR_B, CFG_CONST | at sync points, and every 256 recorded frames |
| `0x28` | STATUS | at lease start and resync, then every second |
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
| `0x20` CFG_ID | 16..23 git hash (8 ASCII); 24..26 version major, minor, patch; 27 id flags; 28..31 CRC32 of the image (`0` = not patched by `patch_firmware.py`); 32..35 `FW_ALGO_HASH`; 36..39 `boot_id`; 40..63 version string, NUL-padded, display only |
| `0x21` CFG_SHEET | 16..49 `touch_sheet[34]` (logical to physical); 50 `config_epoch`; 51 `lease_epoch`; 52 sync reason; 53 capsense protocol; 54 legacy payload offset; 55 `CAPSENSE_UART_PROTOCOL_HINT` |
| `0x22` CFG_THR_A | `touch_threshold[0..23]`, u16, logical |
| `0x23` CFG_THR_B | 16..35 `touch_threshold[24..33]`; 36 `config_epoch` |
| `0x24` CFG_CONST | 24 u16: the algorithm constants of `capsense_internal.h`, in the order of `TOUCH_TRACE_CONST_LIST` in `touch_trace.c` (`CAPSENSE_BASELINE_VARIANCE_A` ... `CAPSENSE_LINK_STALE_RELEASE_MS`) |

Id flags: bit 0 the tree was dirty, bit 1 SIM build, bit 2 `FW_ALGO_HASH`
present, bit 3 version string truncated, bit 4 dirty flag present.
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

STATUS goes out even while the PSoC link is down, so a dead link is told apart
from a firmware without the trace.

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
- **Loss.** A frame that finds fewer than 2 free slots is dropped
  (`ring_drop_total`). Recording resumes at the first frame where 2 slots and
  the staging are free, with a checkpoint of that frame (RECORDS_LOST,
  CKPT_AFTER): its configuration is the recorded one, a change would have raised
  a sync point. Frames in between count as suppressed. A config change, a
  resync or a new lease before that frame makes it a full sync point instead,
  with RECORDS_LOST.
- **Periodic.** A CFG set every 256 recorded frames (when 7 slots are free); a
  checkpoint every checkpoint period (skipped and counted while the staging is
  still being sent).
- So every recorded span starts at a checkpoint, and a replay from it must
  reproduce every touch bit and every later checkpoint.

UsbTx_Task sends STATUS when due, then the checkpoint parts while the ring is
less than half full, then the ring. Trace reports use slot 2 of the 5 ms window
when anything is waiting and slot 3 when 3 or more are (after part 0 at 0 and
part 1 at 1). At 33 frames per second the trace takes about 71 reports per
second; every frame is recorded up to about 185 frames per second. Faster, the
trace records what fits (42 % of the frames at 300 fps in the host model, which
also stalls the host for 40 ms) and every recorded span stays replayable. A host that skips a poll after a slot-3 report
can delay the next mode-1 part by one pass; STATUS counts it.

**Host phase bands (measured on the bench, not in the host model).** The host
takes MI_05 once per USB frame, and the MCU clock (HSI16, no crystal) runs
600 to 960 ppm off the host's frames on the bench board, so the phase of the
host's poll against UsbTx_Task's 1 ms pass slides through a whole millisecond
about every 1.3 s. In 60 to 265 ms of each such cycle (median 80 ms) the host
collects each report only after the next pass has looked at the endpoint:
mode-1 part 1 then goes at 2 ms instead of 1, with or without a lease
(`not_ready_retry` of `0x29`, about 7 % of the frames), and the trace gets no
slot at all, because part 1 takes slot 2 and the endpoint is still busy at
slot 3. At the PSoC's rate the ring rides out most bands; a long one, or one
right after a CFG set, drops a frame and recording resumes with a checkpoint
(RECORDS_LOST). Bench, SIM image at 33 fps for 30 minutes: 26 losses, 34 of
59,955 frames not recorded, every recorded frame and all 922 checkpoints
replayed exactly, mode 1 untouched (`mode1_deferred` 0, no drop). At 200 fps
(the default SIM image) every band costs a loss and about 92 % of the frames
are recorded. A tool's what-if that runs free across such a loss is
approximate after it.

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
and bits 11-12 are clear.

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

3.3 KB of flash (3304 bytes on top of v1.7.0-beta.2) and 968 bytes of RAM (a
ring of 8 reports, the checkpoint staging and one report buffer); no heap, no
USB packet memory, no descriptor change. Touch_Task spends a few microseconds
per frame after the publish; UsbTx_Task one or two per trace report, at the end
of its pass. Building with `TOUCH_TRACE_ENABLE=0` removes it all, `0x2D`
included.

The design gated the trace at 2.8 KB of flash and 1.2 KB of RAM. RAM is within
it; flash is not, by about 500 bytes, and whether to raise the gate or trim the
module is still open. `tests/test_touch_trace.py` reports the 2.8 KB gate as an
expected failure and fails on any growth past the measured size.

## Source and tests

- `Core/Src/touch_trace.c`, `Core/Inc/touch_trace.h`: lease, recording rules,
  ring, STATUS.
- `Core/Src/usb_reporter.c`: the slot decision and the submit at the end of the
  pass; the accounting that keeps trace reports out of the mode-1 statistics
  (`0x29`, `0x2C`).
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
