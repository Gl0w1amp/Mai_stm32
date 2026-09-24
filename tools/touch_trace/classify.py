"""First-pass answers to the tuning questions the trace was built for (spec 5.5).

Basic versions of Q1 (misses), Q2 (ghost candidates), Q6 (first touch after
idle / slow scan), Q7 (per-zone noise and a threshold suggestion), Q8 (link
health) and Q12 (runtime resolution). Each result is a list of plain dicts so
report.py can tabulate and write CSV without knowing the details.
"""
from __future__ import annotations

from . import aquamai as aq
from . import clockfit
from . import joins
from . import trace_io as tio
from . import zones

K_NOISE = 8.0          # threshold >= k * idle sigma (tools/mai_touch_analysis defaults)
F_PRESS = 0.30         # threshold <= f * press peak p5
SLOW_SCAN_US = 100_000


def _pct(values, q):
    return clockfit.quantile(values, q) if values else None


# --------------------------------------------------------------------------
# Q7: per-zone noise, press strength, suggested threshold


def zone_stats(seg, states):
    """Per logical zone: idle sigma of raw - reference, press peaks, the
    firmware threshold in force, and a suggestion in the firmware's units."""
    out = []
    last_cfg = seg.cfgs[max(seg.cfgs)] if seg.cfgs else None
    for logical in range(zones.ZONE_COUNT):
        deltas = joins.zone_deltas(seg, states, logical)
        idle, presses, current = [], [], None
        for fs in sorted(deltas):
            touched = seg.frames[fs].bits >> logical & 1
            if touched:
                current = max(current or 0, deltas[fs])
            else:
                idle.append(deltas[fs])
                if current is not None:
                    presses.append(current)
                    current = None
        if current is not None:
            presses.append(current)
        sigma = joins.robust_sigma(idle)
        thr = last_cfg.thresholds[logical] if last_cfg and last_cfg.complete else None
        p5 = _pct(presses, 0.05)
        noise_floor = max(K_NOISE * sigma, _pct(idle, 0.99) or 0.0)
        suggestion = None
        if p5:
            suggestion = int(round(max(noise_floor, F_PRESS * p5)))
        out.append({
            "zone": zones.name(logical), "logical": logical,
            "channel": last_cfg.sheet[logical] if last_cfg and last_cfg.complete else None,
            "threshold": thr, "idle_frames": len(idle), "idle_sigma": round(sigma, 1),
            "idle_p99": round(_pct(idle, 0.99), 1) if idle else None,
            "presses": len(presses), "press_peak_p5": round(p5, 1) if p5 else None,
            "press_peak_p50": round(_pct(presses, 0.5), 1) if presses else None,
            "suggested_threshold": suggestion,
            "low_margin": bool(p5 and noise_floor >= F_PRESS * p5),
        })
    return out


# --------------------------------------------------------------------------
# Q6: PSoC timing and first touch after idle


def _real(frame):
    return frame is not None and not frame.flags & tio.FLAG_SIM


def frame_intervals(seg):
    """rx intervals between consecutive published PSoC frames (µs), after the
    -1000 µs stamp-glitch correction. Simulator frames (FRAME_B SIM flag) are
    left out: their rate is the simulator's, not the PSoC's."""
    real = {fs: f.rx_us for fs, f in seg.frames.items() if _real(f)}
    rx, fixed = clockfit.correct_rx_glitches(real, seg.us_base)
    seqs = sorted(rx)
    intervals = [rx[b] - rx[a] for a, b in zip(seqs, seqs[1:]) if b == a + 1]
    return intervals, fixed


def first_touch(seg, edge_list):
    """ON edges whose previous PSoC frame came more than 100 ms earlier: the
    PSoC was in slow scan, so the touch waited for the next slow frame."""
    out = []
    for e in edge_list:
        if e.kind != joins.ON or e.publish.kind != "frame":
            continue
        fs = e.publish.frame_seq
        prev = seg.frames.get(fs - 1)
        if not _real(prev) or not _real(e.publish.frame):
            continue
        gap = e.publish.frame.rx_us - prev.rx_us
        if gap > SLOW_SCAN_US:
            out.append({"zone": e.zone, "frame_seq": fs, "gap_ms": round(gap / 1000, 1)})
    return out


# --------------------------------------------------------------------------
# Q12: runtime resolution


def resolution(seg):
    """The PSoC shifts its counts left by (16 - resolution): the trailing
    zero bits common to every raw value of a channel give the shift."""
    out = []
    for ch in range(34):
        values = {f.raw[ch] for f in seg.frames.values()}
        nonzero = [v for v in values if v]
        if not nonzero:
            continue
        combined = 0
        for v in nonzero:
            combined |= v
        shift = (combined & -combined).bit_length() - 1
        out.append({"channel": ch, "distinct": len(values), "shift": shift,
                    "resolution_bits": 16 - shift})
    return out


# --------------------------------------------------------------------------
# Q8: link health


def link_health(seg, transport):
    frames = [seg.frames[fs] for fs in sorted(seg.frames)]
    game_path = {}
    for f in frames:
        for bit, name in tio.GAME_PATH_BITS.items():
            if f.b["game_path"] & bit:
                game_path[name] = game_path.get(name, 0) + 1
    def steps(key):
        values = [f.b[key] for f in frames]
        return sum((b - a) % 256 for a, b in zip(values, values[1:]))
    reasons = {}
    for p in seg.publishes:
        name = tio.PUBLISH_REASONS.get(p.fields["reason"], str(p.fields["reason"]))
        reasons[name] = reasons.get(name, 0) + 1
    last = seg.statuses[-1].fields if seg.statuses else {}
    return {
        "boot": seg.label, "sim": seg.sim,
        "resets": steps("reset_epoch"), "stale_releases": steps("stale_epoch"),
        "config_changes": steps("config_epoch"), "lease_epochs": sorted({f.b["lease_epoch"] for f in frames}),
        "publishes": reasons, "game_path_frames": game_path,
        "protocol": sorted({f.flags & tio.FLAG_PROTOCOL_MASK for f in frames}),
        "status_last": {k: last.get(k) for k in ("ring_high_water", "ckpt_period", "sync_state",
                                                  "link_flags", "mi05_stale_drop",
                                                  "mi05_dropped_frames") if k in last},
        "transport": {k: v for k, v in transport.items() if k not in ("kinds",)},
    }


# --------------------------------------------------------------------------
# Q2: ghost candidates


def ghosts(seg, edge_list, states, mode1_join=None):
    """Firmware ON edges that barely cleared the threshold and let go within 2
    frames (G-MARGINAL), and mode-1 reports whose bits disagree with the touch
    publish they carry (G-PHANTOM: the host saw what the firmware never
    decided). Candidates, not verdicts: a light real tap looks marginal too."""
    out = []
    cfg = seg.cfgs[max(seg.cfgs)] if seg.cfgs else None
    for e in edge_list:
        if e.kind != joins.ON or e.publish.kind != "frame" or cfg is None or not cfg.complete:
            continue
        fs = e.publish.frame_seq
        held = 0
        while seg.frames.get(fs + held) and seg.frames[fs + held].bits >> e.logical & 1:
            held += 1
        deltas = joins.zone_deltas(seg, states, e.logical)
        peak = max((deltas.get(f, 0) for f in range(fs, fs + max(held, 1))), default=0)
        thr = cfg.thresholds[e.logical]
        if held <= 2 and peak < 1.25 * thr:
            out.append({"class": "G-MARGINAL", "zone": e.zone, "frame_seq": fs, "frames_held": held,
                        "peak": peak, "threshold": thr})
    if mode1_join:
        for m, p in mode1_join.mismatched[:200]:
            out.append({"class": "G-PHANTOM", "zone": zones.mask_names(m.touch_bits ^ p.bits),
                        "frame_seq": p.frame_seq, "snapshot_seq": m.snapshot_seq,
                        "mode1_bits": zones.mask_names(m.touch_bits), "publish_bits": zones.mask_names(p.bits)})
    return out


# --------------------------------------------------------------------------
# Q1: misses


TOUCH_GROUP_BASE = {0: 8, 1: 16, 2: 26, 3: 0, 4: 18}    # TouchSensorType -> first logical


def note_zones(judge):
    """Logical zones a judged note listens to: A{button} for taps, holds and
    slide starts; the touch area for touch notes (C: both halves)."""
    area, button = judge.d, judge.c
    if area is None or area < 0:
        return [button] if 0 <= button < 8 else []
    if area == 1:
        return [16, 17]
    base = TOUCH_GROUP_BASE.get(area)
    return [base + button] if base is not None and 0 <= button < 8 else []


def misses(game, clock, edges_by_player, window_ms=150.0):
    """Every non-ghost first-write TooFast/TooLate (not track skip, not
    forced) with what the firmware did on the note's zones around the
    note's judge time: no touch at all (M-NO-TOUCH), touched but no game
    input (M-TRANSPORT), or input the game judged outside the window
    (M-TIMING)."""
    out = []
    notes = joins.j1_notes(game)
    ingame = {}
    for ev in game.kind(aq.IN_GAME):
        ingame.setdefault(ev.player, []).append(ev)
    for (player, index), entry in sorted(notes.items()):
        first, judge = entry.get("first"), entry.get("judge")
        if first is None or first.d not in (aq.TOO_FAST, aq.TOO_LATE):
            continue
        if first.flags & (aq.SR_TRACK_SKIP | aq.SR_FORCE):
            continue
        zs = note_zones(judge) if judge else []
        appear = aq.f32(judge.h) if judge else None
        row = {"player": player, "note": index, "timing": aq.TIMING_NAMES[first.d],
               "class_name": aq.NOTE_CLASSES.get(judge.b, str(judge.b)) if judge else None,
               "zones": " ".join(zones.name(z) for z in zs), "chart_ms": appear}
        fw_hit = game_hit = False
        if appear is not None and clock and clock.pieces and zs:
            lo = joins.chart_to_tick(clock, appear - window_ms)
            hi = joins.chart_to_tick(clock, appear + window_ms)
            lo_ns, hi_ns = game.ns(int(lo)), game.ns(int(hi))
            for e in edges_by_player.get(player, []):
                if e.kind == joins.ON and e.logical in zs and e.publish.host_ns is not None \
                        and lo_ns <= e.publish.host_ns <= hi_ns:
                    fw_hit = True
                    break
            mask = sum(1 << z for z in zs)
            # Taps, holds and slide starts also take the physical button.
            buttons = (1 << judge.c) if judge.d < 0 and 0 <= judge.c < 8 else 0
            for ev in ingame.get(player, []):
                if lo <= ev.tick <= hi and (ev.mask3 & mask or ev.mask2 & buttons):
                    game_hit = True
                    break
        row["firmware_touch"] = fw_hit
        row["game_input"] = game_hit
        row["class"] = ("M-TIMING" if game_hit else "M-TRANSPORT" if fw_hit else "M-NO-TOUCH") \
            if zs else "M-UNMAPPED"
        out.append(row)
    return out
