"""Trace validation (spec 5.3). Analysis refuses a failing trace unless forced.

0. Format: a mode-2 report of another trace_format fails the capture (its
   offsets are not this tool's).
1. Transport integrity: trace_seq / frame_seq gaps, RECORDS_LOST, the STATUS
   loss counters, incomplete records, FRAME_P reports that could not be
   decoded (their previous frame record was lost), recorder drops.
2. Replay exactness: every replayed frame's bits and every checkpoint equal;
   the first divergence is reported by frame, zone and field. A checkpoint
   divergence under the default FMA emulation is re-run with the swapped
   operand order: if that one is exact, the report says toolchain mismatch
   rather than algorithm divergence.
3. Clock fit per boot segment: drift, residual quantiles, SOF agreement.
4. AquaMai sessions: the FrameClock recompute and the hook self-check.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from . import aquamai
from . import clockfit
from . import replay
from . import trace_io as tio

PASS, WARN, FAIL = "pass", "warn", "fail"
_ORDER = {PASS: 0, WARN: 1, FAIL: 2}
STATUS_COUNTERS = ("frames_suppressed_total", "ring_drop_total", "trace_abort_total",
                   "mode1_deferred_total", "mode1_stale_after_trace", "ckpt_skipped_total",
                   "publish_marker_drop", "missed_collections")


@dataclass
class Check:
    name: str
    status: str
    detail: str
    scope: str = ""


@dataclass
class SegmentResult:
    segment: object
    algo: object = None
    engine: object = None
    replay: object = None
    fit: object = None
    transport: dict = field(default_factory=dict)
    const_problems: list = field(default_factory=list)
    toolchain: str | None = None


@dataclass
class Validation:
    capture: object
    checks: list = field(default_factory=list)
    segments: list = field(default_factory=list)
    chart_clock: object = None

    @property
    def status(self):
        worst = PASS
        for check in self.checks:
            if _ORDER[check.status] > _ORDER[worst]:
                worst = check.status
        return worst

    @property
    def passed(self):
        return self.status != FAIL

    def add(self, name, status, detail, scope=""):
        self.checks.append(Check(name, status, detail, scope))


def _counter_delta(statuses, name, width=16):
    if not statuses:
        return None
    values = [s.fields[name] for s in statuses if name in s.fields]
    if not values:
        return None
    mod = 1 << width
    total = 0
    for a, b in zip(values, values[1:]):
        total += (b - a) % mod
    return total, values[-1]


def transport(seg):
    frames = sorted(seg.frames)
    missing = 0
    for a, b in zip(frames, frames[1:]):
        missing += b - a - 1
    lost_flags = sum(1 for f in seg.frames.values() if f.flags & tio.FLAG_RECORDS_LOST)
    pub_markers = sorted(p.fields["pub_epoch"] for p in seg.publishes)
    frame_pub = [seg.frames[fs].b["pub_epoch"] for fs in frames]
    pub_steps = sum((b - a) % 256 for a, b in zip(frame_pub, frame_pub[1:]))
    out = {
        "reports": len(seg.reports),
        "kinds": tio.kind_counts(seg.reports),
        "trace_seq_missing": tio.trace_seq_gaps(seg.reports),
        "frames_recorded": len(frames),
        "frame_encodings": tio.frame_encodings(seg),
        "frame_p_undecodable": dict(seg.p_undecodable),
        "frame_seq_span": (frames[0], frames[-1]) if frames else None,
        "frames_not_recorded_in_span": missing,
        "records_lost_flags": lost_flags,
        "orphan_halves": dict(seg.orphans),
        "incomplete_ckpts": sum(1 for c in seg.ckpts.values() if not c.complete),
        "incomplete_cfgs": sum(1 for c in seg.cfgs.values() if not c.complete),
        "publish_markers": len(pub_markers),
        "pub_epoch_steps_between_frames": pub_steps,
        "sim": seg.sim,
    }
    for name in STATUS_COUNTERS:
        delta = _counter_delta(seg.statuses, name, 8 if name == "publish_marker_drop" else 16)
        if delta is not None:
            out[name] = {"during": delta[0], "last": delta[1]}
    return out


def validate(capture, algo_file=None, algo_rev=None, header_file=None,
             fma=replay.DEFAULT_FMA, detail=False, engine_cache=None):
    result = Validation(capture=capture)
    cache = engine_cache if engine_cache is not None else {}
    if capture.unsupported:
        total = sum(capture.unsupported.values())
        result.add("format", FAIL, f"{total} mode-2 reports this tool cannot read: "
                   + "; ".join(f"{what} x{n}" for what, n in capture.unsupported.items()))
    if capture.problems:
        result.add("decode", WARN, f"{len(capture.problems)} problems, first: {capture.problems[0]}")
    segments = tio.segments(capture)
    if not segments:
        result.add("trace", WARN, "no mode-2 trace reports (old firmware, no lease, or mode 1 only)")
    for seg in segments:
        sr = SegmentResult(segment=seg)
        result.segments.append(sr)
        scope = seg.label
        sr.transport = t = transport(seg)
        enc = t["frame_encodings"]
        undecodable = enc["P_undecodable"]
        loss = (t["trace_seq_missing"] + t["records_lost_flags"] + sum(t["orphan_halves"].values())
                + undecodable)
        status = PASS if loss == 0 and not t["incomplete_ckpts"] else WARN
        extra = ", ".join(f"{k} +{v['during']}" for k, v in t.items()
                          if isinstance(v, dict) and "during" in v and v["during"])
        compact = ""
        if enc["ABS12"] or enc["DELTA12"] or undecodable:
            compact = (f" ({enc[tio.TWO_REPORT]} FRAME_A+B, {enc['ABS12']} ABS12, "
                       f"{enc['DELTA12']} DELTA12 FRAME_P)")
        result.add("transport", status,
                   f"{t['reports']} reports, {t['frames_recorded']} frames{compact}; trace_seq missing "
                   f"{t['trace_seq_missing']}, RECORDS_LOST {t['records_lost_flags']}, frames not "
                   f"recorded inside the span {t['frames_not_recorded_in_span']}"
                   + (f", FRAME_P not decodable {undecodable} "
                      f"({', '.join(f'{k} {v}' for k, v in sorted(t['frame_p_undecodable'].items()))})"
                      if undecodable else "")
                   + (f"; STATUS {extra}" if extra else ""), scope)

        identity = seg.identity()
        try:
            sr.algo = replay.resolve_algo(identity, algo_file, algo_rev, header_file)
        except replay.AlgoSourceError as exc:
            result.add("algorithm source", FAIL, str(exc), scope)
            continue
        note = "; ".join(sr.algo.notes)
        result.add("algorithm source", PASS if sr.algo.reliable else WARN,
                   sr.algo.label + (f" ({note})" if note else ""), scope)
        records = [seg.cfgs[fs].consts for fs in sorted(seg.cfgs) if tio.CFG_CONST in seg.cfgs[fs].parts]
        consts = records[0] if records else None
        key = (sr.algo.label, sr.algo.core, sr.algo.header, fma,
               tuple(sorted(consts.items())) if consts else None)
        try:
            sr.engine = cache.get(key) or replay.Engine(sr.algo, fma=fma, recorded=consts)
            cache[key] = sr.engine
        except replay.AlgoSourceError as exc:
            result.add("replay", FAIL, str(exc), scope)
            continue
        if not _check_constants(result, sr, records, scope):
            continue
        try:
            sr.replay = replay.walk(seg, sr.engine, detail=detail)
        except (replay.AlgoSourceError, RuntimeError) as exc:
            result.add("replay", FAIL, str(exc), scope)
            continue
        rep = sr.replay
        if not rep.replayable:
            result.add("replay", WARN,
                       f"nothing replayable: {len(rep.spans)} usable checkpoints, none followed by "
                       f"a recorded frame; {rep.unsynced_frames} frames without a checkpoint to "
                       "start from", scope)
        elif rep.exact:
            result.add("replay", PASS,
                       f"exact: {rep.frames_matched} frames, {rep.ckpts_matched} checkpoints, "
                       f"{len(rep.spans)} spans, ops R{rep.ops['R']} S{rep.ops['S']} C{rep.ops['C']}"
                       + (f", {rep.unsynced_frames} frames outside any span" if rep.unsynced_frames else ""),
                       scope)
        else:
            first = rep.divergences[0]
            sr.toolchain = _toolchain_probe(seg, sr, fma)
            result.add("replay", FAIL,
                       f"{rep.frames_checked - rep.frames_matched} of {rep.frames_checked} frames and "
                       f"{rep.ckpts_checked - rep.ckpts_matched} of {rep.ckpts_checked} checkpoints "
                       f"differ; first: {first.describe()}"
                       + (f"; {sr.toolchain}" if sr.toolchain else ""), scope)
        sr.fit = clockfit.fit_segment(seg)
        if sr.fit is None:
            result.add("clock", WARN, "too few reports to fit the device clock", scope)
        else:
            s = sr.fit.summary()
            sof = s.get("sof") or {}
            status = PASS
            if sof.get("diff_ppm") is not None and abs(sof["diff_ppm"]) > 200:
                status = WARN
            # A report reaches the host within a USB frame or two of send_us:
            # a median residual of several ms means the fit misplaces reports.
            if s["residual_us"]["p50"] > 3000:
                status = WARN
            steps = s.get("steps") or []
            result.add("clock", status,
                       f"drift {s['drift_ppm']} ppm ({s['method']}), residual p1/p50/p99 "
                       f"{s['residual_us']['p1']}/{s['residual_us']['p50']}/{s['residual_us']['p99']} us"
                       + (f", SOF {sof.get('diff_ppm')} ppm over {sof.get('samples')} samples"
                          if "diff_ppm" in sof else "")
                       + (f", {len(steps)} device clock step(s) of "
                          + "/".join(f"{st['jump_us'] / 1000:.1f}" for st in steps)
                          + " ms (lost ms ticks, e.g. a settings flash write)" if steps else ""),
                       scope)
    if len({s.segment.source for s in result.segments}) < len(result.segments):
        result.add("boots", WARN if len(result.segments) > 1 else PASS,
                   f"{len(result.segments)} boot segments: the clock fit and replay are split there")
    if capture.game is not None:
        _validate_game(result, capture.game)
    return result


def _check_constants(result, sr, records, scope):
    """The replay builds with the recorded CFG_CONST values (replay.Engine), so
    a header that differs is a note, not a gate: it is what a tuned header, a
    header-only commit or an older release looks like. Records of one boot
    that disagree are a FAIL: the values are compile-time constants."""
    engine = sr.engine
    if not records:
        result.add("constants", WARN, f"no CFG_CONST record: the constants come from {replay.HEADER_PATH} "
                   f"at {sr.algo.label}", scope)
        return True
    if any(r != records[0] for r in records[1:]):
        result.add("constants", FAIL, f"{len(records)} CFG_CONST records of one boot disagree", scope)
        return False
    sr.const_problems = engine.header_differences()
    parts = [f"replay uses the {len(engine.recorded)} recorded CFG_CONST values"]
    if sr.const_problems:
        parts.append(f"the header at {sr.algo.label} differs: " + "; ".join(sr.const_problems[:4])
                     + (f" (+{len(sr.const_problems) - 4} more)" if len(sr.const_problems) > 4 else ""))
    else:
        parts.append("they equal the header, by exact name")
    unrecorded = engine.unrecorded_referenced()
    if unrecorded:
        parts.append(f"not in CFG_CONST, taken from the header: {', '.join(unrecorded)}")
    result.add("constants", PASS, "; ".join(parts), scope)
    return True


def _toolchain_probe(seg, sr, fma):
    if fma != replay.DEFAULT_FMA or not any(d.what == "checkpoint" for d in sr.replay.divergences):
        return None
    try:
        other = replay.walk(seg, sr.engine.derive(fma="fused-raw"))
    except (replay.AlgoSourceError, RuntimeError):
        return None
    if other.exact and other.replayable:
        return ("toolchain mismatch: the swapped FMA operand order (fused-raw) replays exactly, "
                "so the firmware was built by a compiler that fuses the other product")
    return None


def _validate_game(result, game):
    meta = game.metadata or {}
    hooks = meta.get("hooks") or {}
    if hooks:
        missing = hooks.get("missing") or []
        failures = hooks.get("failures") or []
        status = PASS if not missing and not failures else WARN
        result.add("hooks", status, f"{hooks.get('applied')}/{hooks.get('expected')} applied"
                   + (f", missing {', '.join(missing)}" if missing else "")
                   + (f", {len(failures)} runtime failures" if failures else ""))
    flags = game.header.get("flags", 0)
    if flags & (aquamai.EVENTS_DROPPED | aquamai.RAW_DROPPED):
        buffer = meta.get("buffer") or {}
        result.add("recorder", WARN, f"capture buffer full: dropped events "
                   f"{buffer.get('dropped_events')}, raw {buffer.get('dropped_raw_reports')}, at chart ms "
                   f"{buffer.get('buffer_full_at_chart_ms')}")
    else:
        result.add("recorder", PASS, f"{game.header['count']} records, nothing dropped")
    clock = aquamai.chart_clock(game)
    result.chart_clock = clock
    if clock.checked:
        status = PASS if clock.within == clock.checked else WARN
        result.add("frameclock", status, f"recompute within max(2 ULP, 2 us) on {clock.within}/"
                   f"{clock.checked} frames, worst {clock.worst_ms * 1000:.2f} us")
    else:
        result.add("frameclock", WARN, "no running FrameClock records")
