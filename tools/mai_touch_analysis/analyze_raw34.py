#!/usr/bin/env python3
"""Analyze a RAW_34 capture and propose the threshold[34] the Hub would write back.

Input: a CSV from record_raw34.py with columns  t_ms, ch00 .. ch33  (absolute raw counts).
       (Also accepts the old VOFA single-channel focus CSV via --vofa-focus: only the
        first column I0 is the real raw; I1/I2 are enter/release threshold LINES, not sensors.)

Press detection is MAGNITUDE-based (a press sits near the channel's peak), not a fixed k*sigma
gate — a sigma gate misfires when idle carries a slow structured component (drift, or the
capsense_sim triangle wave). Two noise scales are tracked:
  - sigma_hf  : per-sample jitter (MAD of diff)
  - idle_sig  : robust spread of the IDLE band, which captures slow waves/drift
The threshold must clear the idle band, so the noise floor uses idle_sig, not sigma_hf:
  threshold = clamp( max( k_noise * idle_sig,  f_press * press_p5 ),  lo,  hi )
  LOW-MARGIN when the noise floor cannot sit safely below a real press (k*idle_sig >= f*press_p5).

The proposed threshold is what the Hub would send via CMD_WRITE_MONO_THRESHOLD (0x06),
in baseline-relative (variance = raw - baseline) units matching the firmware runtime decision.

--sim runs ground-truth assertions for the capsense_sim firmware (synthetic ring, press
       delta 2300..4100): every channel must show pulses in band and a threshold that sits
       strictly between the idle band and the synthetic press.
"""
import argparse, sys
import numpy as np
import pandas as pd

SENSOR_COUNT = 34
PRESS_MIN_PEAK = 300.0          # below this peak a channel is treated as never pressed


def mad(v):
    v = np.asarray(v, float)
    if v.size == 0:
        return 0.0
    return float(1.4826 * np.median(np.abs(v - np.median(v))))


def mad_sigma_diff(x):
    d = np.diff(x.astype(np.float64))
    return mad(d) / np.sqrt(2.0) if d.size else 0.0


def count_segments(mask, min_len=4):
    n, i, segs = mask.size, 0, 0
    while i < n:
        if mask[i]:
            j = i
            while j < n and mask[j]:
                j += 1
            if j - i >= min_len:
                segs += 1
            i = j
        else:
            i += 1
    return segs


def analyze_channel(x, k_noise, f_press, lo, hi):
    x = x.astype(np.float64)
    sigma_hf = mad_sigma_diff(x)
    baseline = float(np.median(x[x <= np.percentile(x, 40)]))
    d = x - baseline
    peak = float(np.percentile(d, 99.5))

    pressed = peak >= PRESS_MIN_PEAK
    press_mask = d > 0.5 * peak if pressed else np.zeros_like(d, bool)
    idle_mask = d < 0.25 * peak if pressed else np.ones_like(d, bool)

    idle_d = d[idle_mask]
    idle_sig = mad(idle_d)                       # robust idle spread (captures slow wave/drift)
    idle_band = float(np.percentile(idle_d, 99)) if idle_d.size else 0.0

    press_d = d[press_mask]
    if press_d.size >= 5:
        p5, p50, p95 = (float(np.percentile(press_d, q)) for q in (5, 50, 95))
    else:
        p5 = p50 = p95 = 0.0
    presses = count_segments(press_mask)

    noise_floor = max(k_noise * idle_sig, idle_band)
    press_term = f_press * p5
    threshold = float(np.clip(max(noise_floor, press_term) if p5 > 0 else noise_floor, lo, hi))
    snr = p50 / idle_sig if idle_sig > 0 else float("inf")
    low_margin = (not pressed) or (p5 <= 0) or (noise_floor >= press_term)

    return dict(baseline=baseline, sigma_hf=sigma_hf, idle_sig=idle_sig, noise_floor=noise_floor,
                presses=presses, press_p5=p5, press_p50=p50, press_p95=p95, peak=peak,
                snr=snr, press_term=press_term, threshold=int(round(threshold)),
                pressed=pressed, low_margin=low_margin)


def load(path, vofa_focus):
    df = pd.read_csv(path)
    if vofa_focus:
        return {0: df[df.columns[0]].dropna().to_numpy()}
    chans = {}
    for c in range(SENSOR_COUNT):
        name = f"ch{c:02d}"
        if name in df.columns:
            chans[c] = df[name].dropna().to_numpy()
    if not chans:
        for i, c in enumerate(df.columns[:SENSOR_COUNT]):
            chans[i] = df[c].dropna().to_numpy()
    return chans


def main():
    ap = argparse.ArgumentParser(description="Analyze RAW_34 capture -> proposed threshold[34].")
    ap.add_argument("csv", help="capture CSV from record_raw34.py")
    ap.add_argument("--vofa-focus", action="store_true", help="input is an old single-channel VOFA focus CSV")
    ap.add_argument("--k-noise", type=float, default=8.0, help="noise floor = k_noise * idle_sig")
    ap.add_argument("--f-press", type=float, default=0.30, help="press target = f_press * press_p5")
    ap.add_argument("--lo", type=float, default=40.0, help="threshold lower clamp (counts)")
    ap.add_argument("--hi", type=float, default=4000.0, help="threshold upper clamp (firmware MAX)")
    ap.add_argument("--sim", action="store_true", help="run capsense_sim ground-truth assertions")
    args = ap.parse_args()

    chans = load(args.csv, args.vofa_focus)
    results = {c: analyze_channel(x, args.k_noise, args.f_press, args.lo, args.hi)
               for c, x in chans.items()}

    print(f"== {args.csv}  ({len(chans)} channels) ==")
    print(f"{'ch':>3} {'base':>6} {'sig_hf':>6} {'idle_sig':>8} {'press_p50':>9} {'peak':>6} "
          f"{'snr':>6} {'noise_fl':>8} {'f*p5':>6} {'thr':>6}  flag")
    for c in sorted(results):
        r = results[c]
        flag = "LOW-MARGIN" if r["low_margin"] else "active"
        print(f"{c:>3} {r['baseline']:>6,.0f} {r['sigma_hf']:>6.1f} {r['idle_sig']:>8.1f} "
              f"{r['press_p50']:>9,.0f} {r['peak']:>6,.0f} {r['snr']:>6,.0f} {r['noise_floor']:>8,.0f} "
              f"{r['press_term']:>6,.0f} {r['threshold']:>6}  {flag}")

    thr = [results[c]["threshold"] if c in results else 0 for c in range(SENSOR_COUNT)]
    active = [c for c in sorted(results) if not results[c]["low_margin"]]
    print("\nproposed threshold[34] (raw counts, Hub -> WRITE_MONO_THRESHOLD 0x06):")
    print(" ", thr)
    print(f"confident channels: {active}   ({len(active)}/{len(results)})")

    if args.sim:
        print("\n== capsense_sim ground-truth self-check ==")
        SIM_LO, SIM_HI = 1500, 4500       # firmware delta 2300..4100 + slack
        touched = [c for c in results if results[c]["pressed"]]
        ok = bool(touched)
        if not touched:
            print("  FAIL: no synthetic presses detected — did the stream flow? is this a sim build?")
        for c in touched:
            r = results[c]
            in_band = SIM_LO <= r["press_p50"] <= SIM_HI
            between = r["noise_floor"] < r["threshold"] < r["press_p50"]
            tag = "ok" if (in_band and between and not r["low_margin"]) else "BAD"
            ok = ok and tag == "ok"
            print(f"  ch{c:02d}: press_p50={r['press_p50']:>5,.0f} [band {SIM_LO}-{SIM_HI}]  "
                  f"thr={r['threshold']:>4}  idle_sig={r['idle_sig']:>4.1f}  noise_fl={r['noise_floor']:>4.0f} -> {tag}")
        print(f"\n  SELF-CHECK: {'PASS' if ok else 'FAIL'}  ({len(touched)} channels exercised)")
        return 0 if ok else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
