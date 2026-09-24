# mai host-side touch analysis (prototype)

Prototype for moving **threshold/mapping ANALYSIS** off the STM32 firmware and onto the host
(the Hub). The firmware keeps the runtime touch *decision* (baseline IIR + hold/hysteresis +
the CDC `0x28/0x29` game output); the host only *computes* values and writes them back via
`CMD_WRITE_MONO_THRESHOLD (0x06)` / `CMD_WRITE_TOUCH_SHEET (0x08)`.

HID-only (no serial). Validated end-to-end against a connected `capsense_sim` device.

## Scripts

### `record_raw34.ps1` + `record_raw34.bat` — hand-off recorder (NO Python)
Pure PowerShell + Win32/HID P/Invoke — give these two files to anyone with the hardware.
They **double-click `record_raw34.bat`** (captures 1 minute, writes `raw34_<timestamp>.csv` next
to the .bat) and send the CSV back. No Python, no pip, no admin; Windows only.

```
record_raw34.bat                       # double-click: 60 s capture
record_raw34.bat -Seconds 90           # change duration
powershell -ExecutionPolicy Bypass -File record_raw34.ps1 -List
```
Tell the recipient to **touch each of the 34 zones, one at a time**, during the capture.
(If 0 frames: the Hub app may own the device — close it and retry.)

### `record_raw34.py` — recorder (Python; dev use)
Pulls the firmware **RAW_34** per-physical-channel raw stream into CSV (`t_ms, ch00..ch33`).

```
python record_raw34.py --list                 # show matching 0xFFCA collections
python record_raw34.py --seconds 30 --out cap.csv
```

Transport / protocol (matches the Hub source byte-for-byte):
- command  : Vendor HID `usage_page=0xFFCA usage=0x0002`; frame `[0xFF,cmd,len,payload..,checksum]`
             (`checksum = Σ[0xFF..payload] mod 256`), written as `[0x00]+64` bytes.
- enter    : `cmd=0x09 (CMD_TO_DEBUG_MODE)` payload `[0x01]` (RAW_34); exit `cmd=0x0B`.
- RAW_34   : HID `usage_page=0xFFCA usage=0x0001`, 24-byte reports
             `[0xA5,0x5A,seq,part,count, u16le*count]`, 4 parts → 34 channels.

If you get 0 frames: the Hub app may own the device — close it and retry.

### `analyze_raw34.py` — analyzer
Per-channel baseline / noise / press stats → proposed `threshold[34]`.

```
python analyze_raw34.py cap.csv               # propose thresholds
python analyze_raw34.py cap.csv --sim          # + capsense_sim ground-truth self-check
python analyze_raw34.py old_vofa.csv --vofa-focus   # old single-channel focus CSV (I0 only)
```

Threshold model (baseline-relative, matching the firmware decision units):
```
threshold = clamp( max( k_noise * idle_sig,  f_press * press_p5 ),  lo, hi )
```
- `idle_sig`  robust idle spread (captures slow waves/drift), NOT just per-sample jitter.
- press detection is magnitude-based (near the channel peak), so a structured idle
  (drift / the sim triangle wave) does not get mistaken for presses.
- `LOW-MARGIN` flag = the noise floor cannot sit safely below a real press (SNR too small).
Tunables: `--k-noise` (default 8), `--f-press` (default 0.30), `--lo`/`--hi`.

## A1 vs A2

- **A1 (done):** recorder + threshold analyzer, validated on the sim device. The sim's raw is
  **synthetic** (`capsense_sim.c`: triangle idle + ring pulses, delta 2300–4100), so this proves
  the *pipeline + algorithm correctness against known ground truth* — not real-glass numbers.
- **A2 (todo):** run the recorder on a **real (non-sim) device + real glass** to tune `k_noise`/
  `f_press`; add **guided global channel→zone mapping** (34×34 response matrix → assignment with
  conflict/swap/dead-channel detection) emitting `touch_sheet[34]`. Then port to Rust
  (`src-tauri/src/sessions/mai/analysis.rs`).

Captures (`*.csv`) are gitignored; `sim_capture.csv` is a throwaway sample.
