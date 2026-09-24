# touch_trace: offline replay and analysis of the play-time touch trace

The firmware's touch trace (MI_05 mode 0x02, leased with command 0x2D) carries
every published PSoC frame's raw counts, the firmware's touch bits, µs stamps,
epochs, periodic checkpoints of the whole decision state and the build
identity. This tool reads a capture of it, replays the **real**
`Core/Src/capsense_core.c` natively and bit-exactly, checks the capture
against itself, aligns the device clock with the host and first answers the
tuning questions (why a note was missed, which touches look like ghosts,
per-zone noise and thresholds, link health). It also runs firmware what-ifs:
the same raw input through other thresholds, sheets or constants.

Wire format and lease: `docs/touch-trace.md` and
`docs/touch-hid-protocol.md` (firmware branch). This README covers the
analysis side, including how it reads the one-report frame FRAME_P
("FRAME_P" below).

## Requirements

- Python 3.10+. No third-party packages: numpy, pandas and matplotlib are not
  needed (plots in the report are inline SVG), so the host test suite runs on
  a bare CI Python.
- A host C compiler for the replay: `gcc` on PATH, `HOST_CC`, or MSYS2's
  `C:\msys64\mingw64\bin\gcc.exe` (the same lookup as `tests/native_harness.py`).
- A git checkout of this repository: the replay picks the
  `capsense_core.c` revision the trace was recorded with from git history.

## Inputs

| Capture | Written by | What it holds |
|---|---|---|
| `*.mtrc.gz` bench capture | `scripts/touch_hid_monitor.py --trace` | every MI_05 report (mode 1 and 2) with its `perf_counter_ns` arrival time |
| AquaMai session folder | AquaMai `[Utils.InputTrace]` (`UserData/AquaMai/InputTrace/<session>/`) | the same device reports in the game's Stopwatch domain, plus the game side: FrameClock, serial batches, TpLog, InGame, judgements, score writes, slides, chart |

Bench file layout (gzip stream): `b"MAITRC01"`, u32 LE header length, that
many bytes of UTF-8 JSON (`format`, `clock`, `created_utc`, `vid`, `pid`,
`serial_hash`, `board_info`, `notes`), then records until EOF: u64 LE host ns,
u16 LE length, the HID input report starting with report id 0x31. The AquaMai
folder follows AquaMai's export contract (schema 1: `events.bin(.gz)` with a
64-byte header and 100-byte records, `raw.bin(.gz)`, `chart.json(.gz)`,
`metadata.json`); `aquamai.py` documents the fields it uses.

## Commands

Run from the repository root (`py -B` on Windows, `python3` elsewhere):

```
py -B tools/touch_trace info     CAPTURE
py -B tools/touch_trace validate CAPTURE [--json]
py -B tools/touch_trace replay   CAPTURE [--threshold B2=1500] [--define NAME=VALUE] [--sheet FILE] [--csv OUT]
py -B tools/touch_trace report   CAPTURE --out DIR
py -B tools/touch_trace synth    OUT.mtrc.gz [--frames N] [--second-boot N] [--sim] [--frame-p]
```

`info` prints the report kinds per boot and, when the trace has FRAME_P,
how its frame records came: `two_report` (FRAME_A + FRAME_B), `ABS12`,
`DELTA12`, and `P_undecodable` with the reason.

- `validate` exits 1 when the capture fails (see below). `replay` with a
  variant and `report` refuse a failing capture unless `--force`.
- `--algo-file F [--header-file H]` or `--algo-rev REV` replay a specific
  `capsense_core.c` instead of the one CFG_ID names.
- `--define` takes the **exact** name of a constant that `capsense_core.c`
  reads (e.g. `CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES=3`,
  `CAPSENSE_LINK_STALE_RELEASE_MS=600`). A typo, or a header macro the
  decision never reads (`CAPSENSE_DEBUG_*`, `CAPSENSE_UART_*`,
  `CAPSENSE_AMBIGUOUS_CHECKSUM_LOCK_FRAMES`), is refused: it would build,
  change nothing and look like a finding. `--threshold` takes a zone
  (`A1`..`E8`) or logical index 0..33. `--sheet` takes 34 channel numbers
  (JSON list or whitespace separated).
- `synth` writes a synthetic bench capture (see below) to try the tool
  without hardware.
- `whatif` (game-level what-if) exits 2: not implemented, see "Not yet".

## How the replay works

- **Source.** From the trace's CFG_ID: `FW_ALGO_HASH` (the first 8 hex digits
  of the `capsense_core.c` blob id at build time; it also covers dirty and
  unscripted builds). If `FW_GIT_HASH` names a commit whose `capsense_core.c`
  is that blob, that commit is used (header-only commits such as c578038
  exist, so only the build's own revision has the matching header); else the
  working tree, else the newest commit in `git log --all` that introduced the
  blob; failing all that `FW_GIT_HASH`. The identity is "unreliable" (a WARN,
  not a failure) when the CRC is 0, the build is dirty without an algorithm
  hash, or nothing matches; self-validation then decides.
- **Build.** `replay.py` strips the includes of `capsense_core.c`, splices it
  into `tests/native/capsense_replay.c` (`NativeBuilder.build(...,
  cflags=("-ffp-contract=off",))`) and passes every constant **as a `-D`
  define by its exact name**: the 24 the trace records in CFG_CONST with the
  recorded value, every other `CAPSENSE_*` integer macro of the header with
  the header's. `FW_ALGO_HASH` covers `capsense_core.c` only, so a build with
  a tuned `capsense_internal.h` (a local edit, a header-only commit, an older
  release analysed on a newer tree) replays with what it was built with. The
  header is never spliced, so a what-if can override exactly one constant.
- **Float.** The B/C/E baseline update `b*0.8f + raw*0.2f` is the only float
  in the module (a guard refuses any other). The target computes it as
  `vmul` (raw product, rounded) + `vfma` (one rounding) + truncation; the
  replay rewrites exactly that expression, once, to
  `(float)((double)b*(double)0.8f + (double)(float)(raw*0.2f))`, which is exact.
  Finding while building the tests: for every input the firmware can update
  with, the exact value is `(4b + raw)/5` plus less than 0.001, so fused,
  swapped-operand and unfused evaluation all truncate to `(4b + raw) // 5`
  (`tests/native/fma_domain_test.c` sweeps the whole domain). The rewrite and
  the swapped-operand probe in `validate.py` are kept because they cost
  nothing, but a toolchain difference cannot show up in this expression.
- **Ops.** The fixture reads a binary op stream: `C` thresholds + sheet,
  `K` a 288-byte checkpoint, `R` reset, `S` stale release (the last frame
  exactly `CAPSENSE_LINK_STALE_RELEASE_MS` old, so it always fires), `F` a
  frame (writes the 5 packed touch bits), `D` the 288-byte state (the
  firmware's own `capsense_trace_export_state()` when the module has it).
- **Walk.** Per source and MCU boot (split where `send_us` runs backwards or
  the boot_id changes), frames are keyed by `frame_seq`. A span starts at any
  complete CHECKPOINT whose `config_epoch` has a recorded CFG set. For each
  following frame: a `reset_epoch` change sends `R`, else a `stale_epoch`
  change sends `S`; a `config_epoch` change sends `C` with that epoch's CFG
  set; then `F`, whose bits must equal FRAME_B's. Every later checkpoint is
  compared byte for byte (bytes 0..284; epochs are compared through the
  frames) and then loaded again, so each checkpoint interval is an
  independent test. A frame_seq gap, an incomplete FRAME pair or
  `RECORDS_LOST` ends the span until the next usable checkpoint.
- **Variants** start at each boot's first usable checkpoint and run free (no
  reload: checkpoints hold the recorded firmware's state). Frames after a
  recording gap are marked approximate and left out of the summary. A
  variant's stale releases come from the link stalls, not from the recorded
  `stale_epoch` (which only moves where the recorded firmware held
  something): with the recorded timeout, every stale publish (a `pub_epoch`
  step without a reset); with another `CAPSENSE_LINK_STALE_RELEASE_MS`, an
  rx gap between two consecutive frames at least that long (within 3 ms of
  the timeout the result is marked approximate: the firmware polls every
  1 ms tick).

## FRAME_P (one report per plain frame)

Firmware with SOF-synced UsbTx sends a plain frame (no sync, CFG,
checkpoint or loss flag; same epochs, SIM and protocol as the frame record
before it; `isr_frames` one on; snapshot_seq step 1..255; rx step at most
65535 µs) as one report, kind byte `0x80 | enc << 6 | shift << 3 | t33 << 1
| t32`, with the 34 raw values as 12-bit fields: ABS12 `raw >> shift`, or
DELTA12 `(raw - previous raw) >> shift`. The contract is
`.analysis/touch-trace-2026-09-24/contract/compact_frame_and_sof_sync.md`;
`trace_io.frame_p_for()` is a reference encoder that mirrors its section
1.1 exactly (ABS12 first, then DELTA12; shift = min(4, trailing zeros)).

- **Format.** Firmware that sends FRAME_P puts `trace_format` 2 in byte 6 of
  every other report. Format 1 (the first trace firmware) has no FRAME_P, and
  its STATUS bytes 60..63 are zero: they are dropped as unknown.
- **Dispatch.** A FRAME_P has none of the common header past byte 4 (byte 5
  is `frame_seq & 0xFF`, 6 the snapshot step, 7..8 the rx step, 9..12 touch
  bits 0..31), so `decode_report()` looks at the kind byte first. Shift 5..7
  or kind bit 2 set is a decode problem (a WARN), as is a snapshot step of 0.
  A decoded FRAME_P has `kind == FRAME_P` and `frame_seq`, `send_us`,
  `trace_format` None.
- **Chain.** In arrival (= trace_seq) order, a FRAME_P decodes only against
  the frame record right before it: that record was complete (FRAME_A +
  FRAME_B, or a FRAME_P that decoded) and its frame_seq + 1 has the report's
  low byte. Otherwise it is counted as undecodable (reason `chain`), and so is
  every FRAME_P after it until the next FRAME_A + FRAME_B: DELTA12 needs the
  previous raw and every carried field comes from the previous record. They
  show as a frame_seq gap, a WARN on `transport` ("FRAME_P not decodable N")
  and end the replay span as any missing frame does.
- **Alias guard.** trace_seq and the frame_seq byte are both u8. When a
  trace_seq gap lies between the previous record and a FRAME_P whose low byte
  matches, and more than 250 ms of host time separate them, the match may be
  256 frames late (a reader that stalled for a second and whose HID buffer
  kept only the newest reports): it is not decoded (reason `alias_guard`).
  No FRAME_P run exceeds the trace's 600 reports/s, so 256 lost frames take
  at least ~0.43 s.
- **Reconstructed record.** raw, touch bits (t32/t33 from the kind byte),
  `frame_seq = previous + 1`, `rx_us` and `snapshot_seq` = previous + step,
  `isr_frames` = previous + 1, epochs, lease, boot id, `pub_epoch` = previous,
  flags = previous & 0x83. `game_path` is the latest FRAME_B byte 57 or STATUS
  byte 60 before it (the firmware sends a STATUS whenever game_path changes);
  after a trace_seq gap it is unknown (None, "unknown" in link health) until
  the next FRAME_B or STATUS, since the lost report may have been that STATUS.
- **Not on the wire:** `send_us`, `send_fn`, `publish_delay_us` (None). The
  clock fit uses only the reports that carry `send_us`, and the SOF check
  only FRAME_B, so a FRAME_P capture has fewer clock samples (every STATUS,
  CFG, checkpoint part, PUBLISH and two-report frame still counts). A FRAME_P
  frame's decision time is `rx_us` + the segment's median `publish_delay_us`
  of its two-report frames (`Publish.estimated`, `decision_estimated` in
  edges.csv).
- **STATUS bytes 60..63:** `game_path`, `sof_synced` (bit 0 of 61),
  `sync_position` (bits 1-2: 0 = 800 µs, 1 = 133 µs, 2 = 467 µs after SOF),
  `missed_collections` (u16). The last values are in link health; a rising
  `missed_collections` shows in the transport detail. Firmware without
  FRAME_P sends zeros there.

## Validation (`validate`)

| Check | Fails when | Warns when |
|---|---|---|
| transport | | trace_seq gaps, RECORDS_LOST, orphan FRAME halves, FRAME_P that cannot be decoded, incomplete checkpoints, STATUS loss counters rising |
| algorithm source | the source cannot be read | the identity cannot vouch for the source |
| format | a mode-2 report of a `trace_format` other than 1 and 2 (a bench file of another `format` or an AquaMai export of another `schema_version` is refused when read) | |
| constants | CFG_CONST records of one boot disagree | no CFG_CONST record (the header's values are used). A header that differs from CFG_CONST is a note: the replay uses the recorded values |
| replay | any replayed frame's bits or any checkpoint differs; the first divergence names frame, zone and field | nothing replayable |
| clock | | too few reports; SOF disagrees by more than 200 ppm; median residual above 3 ms |
| hooks, recorder, frameclock (AquaMai) | | a hook missing or failing, capture buffer full, a FrameClock recompute outside max(2 ULP, 2 µs) |

## Clock fit

Per boot: `h = a + b·s + e` with `e >= 0` (host arrival never precedes the
device's send), fitted as the lower-hull edge spanning mean(s), which is the
exact minimiser of the total residual. The report gives drift (ppm), residual
p1/p50/p99 (the USB + host latency distribution), a piecewise refit when the
envelope bends by more than 0.3 ms across 30 s windows, a 0.5 %-quantile slope
cross-check and the USB frame-number check (FRAME_B `send_fn`, LCK = 1 and
LSOF = 0 only). The device clock can also step back: a CPU stall loses the HAL
ms ticks of the stall, and on the bench board every settings flash write
(`0x06`, `0x08`) cost about 21 ms. Where the envelope's floor jumps by more
than 5 ms between 0.5 s bins (more than drift can explain) the fit splits and
fits each piece on its own (method `steps`); the SOF check then pools the
slope within the pieces. `rx_us` stamps taken inside the HAL tick update window
(1000 µs early) are corrected where they show as an isolated −1000/+1000 pair
and the stamp's TIM2 counter part is below 100. Stamps are
`(ms·1000 + CNT) mod 2^32`, so after 71.6 min of uptime the counter part is
`(rx + us_base) % 1000`, with `us_base` (the 2^32 wraps before the capture
began) taken from STATUS `uptime_ms`; a boot without STATUS relies on the
interval pair alone.

## Report (`report`)

`report.html` (self-contained) plus CSV:

- `zones.csv`: per zone the idle σ of the value the firmware compares with
  the threshold (from the replayed states: A/D raw − baseline or freeze
  before the frame; B/C/E raw − the baseline after the frame, because the
  standard block moves the baseline 20 % toward raw first), press peaks, the
  threshold in force and a suggestion `max(8·σ, p99 idle, 0.30·press p5)` (the
  `mai_touch_analysis` model, in the firmware's own units), and the runtime
  resolution (Q7, Q12).
- `edges.csv`: every firmware touch edge (frame or PUBLISH), its decision time
  on the device and host clocks, and for ON edges the physical-onset bracket
  (J6: the last frame below max(3σ idle, 0.15·peak)).
- AquaMai sessions: `notes.csv` (NoteJudge + first score write, ghost score
  lists excluded) and `misses.csv` (Q1). Each miss is checked against the
  note's judge window: `Appear + judge_timing_frame·16.67 ms +
  judgeParamTbl[JudgeType][0..14]` (chart.json `param_table`, which includes
  `JudgeAdjustMs`; a built-in copy of the game's table when it is missing).
  `M-TIMING` the game had input on the zones in the window (or up to 50 ms
  after it), `M-TRANSPORT` the firmware touched in the window and the game
  saw nothing, `M-EARLY` the firmware touched only in the 150 ms before the
  window opened, `M-NO-TOUCH` it did not touch, `M-UNMAPPED` slides (no hit
  area geometry yet) and notes without a zone, `M-NO-CLOCK` no FrameClock.
- In the HTML: link health (Q8: resets, stale releases, config changes,
  PUBLISH reasons, game_path, STATUS counters), PSoC frame interval histogram
  and first touches after a slow-scan gap (Q6), the MI_05 mode-1 join (J-MI05:
  which touch publish each mode-1 report carries, by snapshot_seq; unknown
  publishes in between make it "ambiguous", never a phantom), ghost candidates
  (Q2: `G-MARGINAL` edges barely over threshold and gone within 2 frames,
  `G-PHANTOM` mode-1 bits that disagree with their publish), J2/J3/J4 and the
  board-to-player assignment (by edge agreement; the PID is only a prior).

Simulator frames (FRAME_B SIM flag, `scripts/build_firmware.ps1 -SimTouch`)
replay like any other but stay out of the PSoC-rate and first-touch numbers.

## Synthetic captures and tests

`synth.py` makes captures the way the firmware would: the decision is the
native replay from a reset, the producer follows the firmware's record rules
(sync points at lease start and config change; after a loss a checkpoint
alone, with RECORDS_LOST; checkpoints every 64 recorded frames; CFG every
256; PUBLISH on stale and reset; STATUS every second), UsbTx sends one trace
report in slot 2 of each 5 ms window and a second in slot 3 under backlog,
and the device clock drifts against the host. It models the rules, so it
cannot catch a firmware that deviates from them: that takes a real capture.
It does not model the host phase bands in which the trace gets no slot
(docs/touch-trace.md, "Recording rules"), so its captures lose fewer frames
than a board does at the same rate. `Scenario(frame_p=True)` (`synth
--frame-p`) writes plain frames as FRAME_P by `trace_io.frame_p_for()`;
`base_range` sets the idle raw level (a low one, e.g. `(1000, 3000)`, gives
ABS12, presses DELTA12 and onsets two-report frames in one trace);
`game_path_changes` changes the game_path UsbTx stamps, with the STATUS the
firmware then sends. The UsbTx slots stay the unsynced ones (slot 2 backlog
>= 1, slot 3 backlog >= 3), not the SOF-synced slots 2, 3 and 4.

Tests (in the host suite, `python3 -m unittest discover -s tests`):
`tests/test_capsense_replay.py` (golden A/D and B/C/E sequences, the exact
float reference and the domain sweep, checkpoint round trip including a sheet
change mid-hold, the exact-name define guard, the FMA rewrite guard) and
`tests/test_touch_trace_tool.py` (wire format, bench file, boot split, a
synthetic capture with a reset, a stale release, a config change, a recording
loss, an MCU reset and an rx stamp glitch replaying at 100 %, divergence
reporting, the clock fit, the AquaMai loader and joins, the CLI). They also
pin:

- a build with a tuned header replaying exactly, the build's own
  FW_GIT_HASH revision after a header-only commit, and stale-timeout variants;
- zone deltas in the firmware's units, and a marginal B touch;
- an rx stamp glitch after the µs counter wrapped;
- the miss window per note type;
- refusing other format versions;
- FRAME_P: the 12-bit packing, ABS12 at shift 0 and 4, DELTA12 signs and the
  -2048/2047 edges, the DELTA12 shift taken from the previous frame too, every
  rule that forces two reports, the reconstructed FRAME_B fields, STATUS
  60..63; a mixed ABS12/DELTA12/two-report synthetic capture decoding to
  exactly the encoded frames and replaying exactly; a lost report making the
  following FRAME_P undecodable until the next FRAME_A + FRAME_B (reported,
  the rest still exact); game_path reaching FRAME_P through STATUS and going
  unknown after a gap; the alias guard; the clock fit ignoring FRAME_P; and
  `scripts/touch_hid_monitor.py`'s summary counting encodings without false
  frame_seq gaps.

## Not yet

- The game-pipeline model and game-level what-if (spec 5.7, phase P5):
  `game_model.py` is a stub. `replay --threshold/--define/--sheet` answers the
  firmware half exactly.
- `aggregate` across songs and cabinets, slide views and per-miss strip
  charts.
- Real data: everything here is checked against synthetic captures built to
  the wire-format contract; the first bench and AquaMai captures are the real
  test.

`tools/mai_touch_analysis` is the earlier RAW_34 prototype (threshold
proposal from a capture taken in debug mode, which stops the game's touch
path). This tool supersedes it for anything recorded during play.
