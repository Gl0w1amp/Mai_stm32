"""report.html plus CSV tables for one capture.

Self-contained HTML (inline CSS and SVG, no matplotlib), so a report can be
attached to an issue as one file. CSVs: zones.csv (Q7/Q12), edges.csv
(firmware touch edges with J6 brackets and J-MI05 latency context),
notes.csv and misses.csv for AquaMai sessions (J1, Q1).
"""
from __future__ import annotations

import csv
from dataclasses import dataclass, field
import html
import json
from pathlib import Path

from . import aquamai as aq
from . import classify
from . import clockfit
from . import joins
from . import trace_io as tio


@dataclass
class SegmentAnalysis:
    result: object                      # validate.SegmentResult
    pubs: list = field(default_factory=list)
    edges: list = field(default_factory=list)
    zones: list = field(default_factory=list)
    intervals: list = field(default_factory=list)
    glitches_fixed: int = 0
    first_touch: list = field(default_factory=list)
    resolution: list = field(default_factory=list)
    health: dict = field(default_factory=dict)
    ghosts: list = field(default_factory=list)
    mode1: object = None
    brackets: list = field(default_factory=list)


@dataclass
class Analysis:
    validation: object
    segments: list = field(default_factory=list)
    game: dict = field(default_factory=dict)


def analyze(capture, validation):
    analysis = Analysis(validation=validation)
    for sr in validation.segments:
        seg = sr.segment
        sa = SegmentAnalysis(result=sr)
        analysis.segments.append(sa)
        states = sr.replay.states if sr.replay else {}
        sa.pubs = joins.publishes(seg, sr.fit)
        sa.edges = joins.edges(seg, sa.pubs)
        sa.zones = classify.zone_stats(seg, states)
        sa.intervals, sa.glitches_fixed = classify.frame_intervals(seg)
        sa.first_touch = classify.first_touch(seg, sa.edges)
        sa.resolution = classify.resolution(seg)
        sa.health = classify.link_health(seg, sr.transport)
        m1 = joins.mode1_for_segment(capture, seg)
        if m1:
            sa.mode1 = joins.join_mode1(m1, sa.pubs)
        sa.ghosts = classify.ghosts(seg, sa.edges, states, sa.mode1)
        sa.brackets = joins.onset_brackets(seg, sa.edges, states)
    game = capture.game
    if game is not None:
        by_source = {}
        for sa in analysis.segments:
            by_source.setdefault(sa.result.segment.source, []).extend(sa.edges)
        assignment, scores = joins.assign_boards(game, by_source)
        edges_by_player = {}
        for source, player in assignment.items():
            edges_by_player.setdefault(player, []).extend(by_source[source])
        notes = joins.j1_notes(game)
        analysis.game = {
            "assignment": assignment, "assignment_scores": scores,
            "notes": notes, "j2": joins.j2_ingame(game), "j3": joins.j3_batches(game),
            "j4": {src: joins.j4_batches_to_firmware(game, edges) for src, edges in by_source.items()},
            "misses": classify.misses(game, validation.chart_clock, edges_by_player),
        }
    return analysis


# --------------------------------------------------------------------------
# CSV


def _write_csv(path, rows, columns=None):
    if not rows:
        return False
    columns = columns or list(rows[0].keys())
    with open(path, "w", newline="", encoding="utf-8") as out:
        writer = csv.DictWriter(out, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    return True


def edge_rows(analysis):
    rows = []
    for sa in analysis.segments:
        seg = sa.result.segment
        brackets = {(b.edge.logical, b.edge.publish.frame_seq): b for b in sa.brackets}
        for e in sa.edges:
            p = e.publish
            b = brackets.get((e.logical, p.frame_seq)) if e.kind == joins.ON else None
            rows.append({"source": seg.source, "boot": seg.label, "zone": e.zone, "edge": e.kind,
                         "via": p.kind, "frame_seq": p.frame_seq, "snapshot_seq": p.seq,
                         "decision_us": p.device_us,
                         "decision_estimated": int(p.estimated),
                         "host_ms": round(p.host_ns / 1e6, 3) if p.host_ns is not None else "",
                         "contiguous": int(e.contiguous),
                         "onset_below_fs": b.below_fs if b else "",
                         "onset_lag_frames": b.lag_frames if b and b.lag_frames is not None else "",
                         "peak_delta": b.peak if b else ""})
    return rows


def note_rows(analysis, game):
    rows = []
    for (player, index), entry in sorted(analysis.game.get("notes", {}).items()):
        judge, first = entry.get("judge"), entry.get("first")
        rows.append({
            "player": player, "note": index,
            "class": aq.NOTE_CLASSES.get(judge.b, judge.b) if judge else "",
            "button": judge.c if judge else "", "touch_area": judge.d if judge else "",
            "judge": aq.TIMING_NAMES[judge.e] if judge and 0 <= judge.e < 16 else "",
            "diff_ms": round(aq.f32(judge.g), 3) if judge else "",
            "appear_ms": round(aq.f32(judge.h), 3) if judge else "",
            "score_timing": aq.TIMING_NAMES[first.d] if first and 0 <= first.d < 16 else "",
            "score_flags": first.flags if first else "",
            "score_writes": len(entry["scores"]),
        })
    return rows


# --------------------------------------------------------------------------
# HTML


CSS = """
:root{--bg:#fbfbf9;--fg:#1d1d1b;--muted:#6b6b66;--line:#dcdcd6;--card:#ffffff;
--pass:#1f7a4d;--warn:#9a6a00;--fail:#b3261e;--bar:#3a6ea5;--bar2:#c77d2e}
@media (prefers-color-scheme:dark){:root:not([data-theme=light]){--bg:#171716;--fg:#ececea;
--muted:#a3a39e;--line:#34342f;--card:#1f1f1d;--pass:#5fbf8a;--warn:#e0b050;--fail:#ef7a70;
--bar:#7aa7d9;--bar2:#e0a060}}
body{background:var(--bg);color:var(--fg);font:14px/1.5 system-ui,-apple-system,"Segoe UI",sans-serif;
margin:0;padding:24px 16px;max-width:1100px;margin:auto}
h1{font-size:22px;margin:0 0 4px}h2{font-size:17px;margin:28px 0 8px;border-bottom:1px solid var(--line);
padding-bottom:4px}h3{font-size:14px;margin:16px 0 6px}
.muted{color:var(--muted)}table{border-collapse:collapse;width:100%;font-size:13px;margin:6px 0}
th,td{border-bottom:1px solid var(--line);padding:3px 6px;text-align:left;vertical-align:top}
th{font-weight:600}td.num{text-align:right;font-variant-numeric:tabular-nums}
.pass{color:var(--pass);font-weight:600}.warn{color:var(--warn);font-weight:600}
.fail{color:var(--fail);font-weight:600}.wrap{overflow-x:auto}
svg text{fill:var(--muted);font-size:11px}svg .bar{fill:var(--bar)}svg .bar2{fill:var(--bar2)}
svg .axis{stroke:var(--line)}
"""


def _e(value):
    return html.escape(str(value))


def _table(rows, columns=None, limit=None):
    if not rows:
        return "<p class=muted>none</p>"
    columns = columns or list(rows[0].keys())
    shown = rows if limit is None else rows[:limit]
    out = ["<div class=wrap><table><tr>", *(f"<th>{_e(c)}</th>" for c in columns), "</tr>"]
    for row in shown:
        out.append("<tr>")
        for c in columns:
            v = row.get(c, "")
            cls = " class=num" if isinstance(v, (int, float)) and not isinstance(v, bool) else ""
            out.append(f"<td{cls}>{_e('' if v is None else v)}</td>")
        out.append("</tr>")
    out.append("</table></div>")
    if limit is not None and len(rows) > limit:
        out.append(f"<p class=muted>{len(rows) - limit} more rows in the CSV</p>")
    return "".join(out)


def svg_histogram(values, bins=40, width=520, height=150, label="", lo=None, hi=None):
    if not values:
        return "<p class=muted>no data</p>"
    lo = min(values) if lo is None else lo
    hi = max(values) if hi is None else hi
    if hi <= lo:
        hi = lo + 1
    counts = [0] * bins
    for v in values:
        i = int((v - lo) / (hi - lo) * bins)
        counts[min(max(i, 0), bins - 1)] += 1
    top = max(counts)
    plot_h = height - 28
    bw = (width - 40) / bins
    bars = []
    for i, c in enumerate(counts):
        h = plot_h * c / top if top else 0
        bars.append(f'<rect class=bar x="{30 + i * bw:.1f}" y="{8 + plot_h - h:.1f}" '
                    f'width="{max(bw - 1, 1):.1f}" height="{h:.1f}"><title>{lo + i * (hi - lo) / bins:.1f}'
                    f'..{lo + (i + 1) * (hi - lo) / bins:.1f}: {c}</title></rect>')
    return (f'<svg viewBox="0 0 {width} {height}" width="100%" style="max-width:{width}px" role=img '
            f'aria-label="{_e(label)}"><line class=axis x1=30 y1="{8 + plot_h}" x2="{width - 10}" '
            f'y2="{8 + plot_h}"/>{"".join(bars)}<text x=30 y="{height - 4}">{lo:.1f}</text>'
            f'<text x="{width - 10}" y="{height - 4}" text-anchor=end>{hi:.1f} {_e(label)}</text>'
            f'<text x=30 y=8>{top}</text></svg>')


def svg_zone_bars(rows, key, key2=None, width=680, height=170, label=""):
    values = [(r["zone"], r.get(key) or 0, (r.get(key2) or 0) if key2 else 0) for r in rows]
    top = max(max(v, w) for _, v, w in values) or 1
    plot_h = height - 30
    bw = (width - 20) / len(values)
    parts = []
    for i, (zone, v, w) in enumerate(values):
        x = 10 + i * bw
        h = plot_h * v / top
        parts.append(f'<rect class=bar x="{x:.1f}" y="{6 + plot_h - h:.1f}" width="{bw * 0.45:.1f}" '
                     f'height="{h:.1f}"><title>{zone} {key} {v}</title></rect>')
        if key2:
            h2 = plot_h * w / top
            parts.append(f'<rect class=bar2 x="{x + bw * 0.45:.1f}" y="{6 + plot_h - h2:.1f}" '
                         f'width="{bw * 0.45:.1f}" height="{h2:.1f}"><title>{zone} {key2} {w}</title></rect>')
        parts.append(f'<text x="{x + bw * 0.45:.1f}" y="{height - 6}" text-anchor=middle '
                     f'style="font-size:9px">{zone}</text>')
    return (f'<svg viewBox="0 0 {width} {height}" width="100%" style="max-width:{width}px" role=img '
            f'aria-label="{_e(label)}">{"".join(parts)}</svg>')


def render(analysis, capture):
    v = analysis.validation
    out = ["<!doctype html><html lang=en><head><meta charset=utf-8>",
           "<meta name=viewport content='width=device-width,initial-scale=1'>",
           "<title>Touch Trace Report</title><style>", CSS, "</style></head><body>",
           "<h1>Touch trace report</h1>",
           f"<p class=muted>{_e(Path(capture.path).name)} ({_e(capture.origin)}) - "
           f"overall <span class={v.status}>{v.status.upper()}</span></p>",
           "<h2>Validation</h2>"]
    out.append(_table([{"check": c.name, "scope": c.scope,
                        "status": c.status, "detail": c.detail} for c in v.checks]))
    for sa in analysis.segments:
        seg = sa.result.segment
        out.append(f"<h2>{_e(seg.label)}{' (SIM)' if seg.sim else ''}</h2>")
        enc = tio.frame_encodings(seg)
        out.append(f"<p class=muted>frame records: {enc[tio.TWO_REPORT]} FRAME_A+B, {enc['ABS12']} "
                   f"FRAME_P ABS12, {enc['DELTA12']} FRAME_P DELTA12; {enc['P_undecodable']} FRAME_P "
                   "not decodable (previous record lost)</p>")
        rep = sa.result.replay
        if rep and rep.divergences:
            out.append("<h3>First divergences</h3>")
            out.append(_table([{"frame_seq": d.frame_seq, "what": d.what, "where": ", ".join(d.detail[:8])}
                               for d in rep.divergences[:20]]))
        fit = sa.result.fit
        if fit:
            out.append("<h3>Clock</h3>")
            out.append(f"<pre>{_e(json.dumps(fit.summary(), indent=1))}</pre>")
        out.append("<h3>Link health (Q8)</h3>")
        out.append(f"<pre>{_e(json.dumps(sa.health, indent=1, default=str))}</pre>")
        out.append("<h3>PSoC frame interval (Q6)</h3>")
        ms = [i / 1000 for i in sa.intervals]
        sim_frames = sum(1 for f in seg.frames.values() if f.flags & tio.FLAG_SIM)
        if sim_frames:
            out.append(f"<p class=muted>{sim_frames} simulator frames left out of the rate and "
                       "first-touch statistics</p>")
        if ms:
            out.append(f"<p class=muted>{len(ms)} intervals, median {clockfit.quantile(ms, .5):.2f} ms, "
                       f"p99 {clockfit.quantile(ms, .99):.2f} ms; {sa.glitches_fixed} rx stamps corrected "
                       f"by +1000 µs</p>")
            out.append(svg_histogram([m for m in ms if m < 300], label="ms"))
        out.append(f"<p>First touches after a slow-scan gap: {len(sa.first_touch)}</p>")
        out.append(_table(sa.first_touch, limit=20))
        out.append("<h3>Zones (Q7)</h3>")
        out.append(svg_zone_bars(sa.zones, "threshold", "suggested_threshold",
                                 label="threshold (blue) vs suggestion (orange)"))
        out.append(_table(sa.zones))
        if sa.mode1:
            m = sa.mode1
            lat = m.latency_us
            out.append("<h3>MI_05 mode-1 join (J-MI05)</h3>")
            out.append(f"<p>matched {m.matched}, mismatched {len(m.mismatched)}, ambiguous {m.ambiguous}, "
                       f"outside {m.outside}"
                       + (f"; publish to host arrival p50 {clockfit.quantile(lat, .5):.0f} µs, "
                          f"p99 {clockfit.quantile(lat, .99):.0f} µs" if lat else "") + "</p>")
        out.append("<h3>Ghost candidates (Q2)</h3>")
        out.append(_table(sa.ghosts, limit=30))
        lags = [b.lag_frames for b in sa.brackets if b.lag_frames is not None]
        out.append("<h3>Physical onset to firmware edge (J6)</h3>")
        out.append(f"<p class=muted>{len(lags)} ON edges bracketed; lag in frames: "
                   + ", ".join(f"{k}: {lags.count(k)}" for k in sorted(set(lags))) + "</p>")
        out.append("<h3>Resolution (Q12)</h3>")
        bits = sorted({r['resolution_bits'] for r in sa.resolution})
        out.append(f"<p>runtime resolution seen: {', '.join(map(str, bits)) or 'n/a'} bits "
                   f"(from the common trailing zero bits of each channel)</p>")
    if analysis.game:
        g = analysis.game
        out.append("<h2>Game side</h2>")
        out.append(f"<p>board to player: {_e(g['assignment'])} (scores {_e({f'{k[0]}->{k[1]}': round(s, 2) for k, s in g['assignment_scores'].items()})})</p>")
        out.append(f"<p>J2 InGame vs TpLog: {_e(g['j2'])}; J3 TpLog vs SerialBatch: {_e(g['j3'])}</p>")
        for src, js in g["j4"].items():
            lat = [j.latency_us for j in js if j.latency_us is not None]
            out.append(f"<p>J4 source {src}: {len(lat)}/{len(js)} rising batch bits joined"
                       + (f", firmware decision to serial batch p50 {clockfit.quantile(lat, .5) / 1000:.2f} ms, "
                          f"p99 {clockfit.quantile(lat, .99) / 1000:.2f} ms" if lat else "") + "</p>")
        out.append("<h3>Misses (Q1)</h3>")
        out.append(_table(g["misses"], limit=50))
    out.append("<p class=muted>Game-pipeline model and what-if on judgements (spec 5.7) are not "
               "implemented; use <code>replay --threshold/--define</code> for firmware what-ifs.</p>")
    out.append("</body></html>")
    return "".join(out)


def write(analysis, capture, out_dir):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    written = []
    (out_dir / "report.html").write_text(render(analysis, capture), encoding="utf-8")
    written.append("report.html")
    zone_rows = []
    for sa in analysis.segments:
        res = {r["channel"]: r for r in sa.resolution}
        for r in sa.zones:
            row = {"boot": sa.result.segment.label, **r}
            if r.get("channel") in res:
                row["resolution_bits"] = res[r["channel"]]["resolution_bits"]
            zone_rows.append(row)
    if _write_csv(out_dir / "zones.csv", zone_rows):
        written.append("zones.csv")
    if _write_csv(out_dir / "edges.csv", edge_rows(analysis)):
        written.append("edges.csv")
    if analysis.game:
        if _write_csv(out_dir / "notes.csv", note_rows(analysis, capture.game)):
            written.append("notes.csv")
        if _write_csv(out_dir / "misses.csv", analysis.game["misses"]):
            written.append("misses.csv")
    return written
