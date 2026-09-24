"""Joins between the trace's layers (spec 5.4).

Firmware side (any capture):
- edges: touch-bit changes between consecutive recorded publishes;
- J-MI05: a mode-1 report with snapshot_seq s carries the latest touch publish
  with seq <= s (FRAME_B or PUBLISH); where a publish may be unrecorded
  between two known ones (frame gap, missing PUBLISH marker) the join is
  "ambiguous", never a phantom;
- J5: a frame's raw, state and bits are one record (replay detail);
- J6: the physical onset bracket of a firmware touch edge.
Game side (AquaMai sessions): J1 note <-> judge, J2 InGame <-> TpLog, J3 TpLog
<-> SerialBatch, J4 SerialBatch <-> firmware, and board <-> player.
"""
from __future__ import annotations

from bisect import bisect_right
from dataclasses import dataclass, field

from . import aquamai as aq
from . import trace_io as tio
from . import zones

ON, OFF = "on", "off"


@dataclass(slots=True)
class Publish:
    """One touch publish the firmware made (frame or not)."""
    seq: int
    bits: int
    frame_seq: int
    pub_epoch: int
    device_us: int             # decision time: rx + publish delay, or publish_us
    host_ns: float | None
    kind: str                  # "frame" | "stale" | "reset"
    frame: object = None
    # FRAME_P carries no publish_delay_us: device_us is rx + the segment's
    # median delay of the frames that have one
    estimated: bool = False


@dataclass(slots=True)
class Edge:
    source: int
    boot: int
    logical: int
    kind: str                  # on | off
    publish: Publish
    previous: Publish
    contiguous: bool           # previous is the publish right before it

    @property
    def zone(self):
        return zones.name(self.logical)


def publishes(seg, fit=None):
    """Touch publishes of a boot segment in snapshot order, with whether each
    one directly follows the previous (nothing unrecorded in between)."""
    out = []
    known = sorted(f.b["publish_delay_us"] for f in seg.frames.values()
                   if f.b["publish_delay_us"] is not None)
    typical = known[len(known) // 2] if known else 0
    for fs in sorted(seg.frames):
        f = seg.frames[fs]
        delay = f.b["publish_delay_us"]
        dev = f.rx_us + (typical if delay is None else delay)
        out.append(Publish(f.b["snapshot_seq"], f.bits, fs, f.b["pub_epoch"], dev,
                           fit.to_host_ns(dev) if fit else None, "frame", f, delay is None))
    for p in seg.publishes:
        fields = p.fields
        index = seg.reports.index(p)
        send = seg.send_us[index]
        dev = send - ((p.send_us - fields["publish_us"]) % tio.U32)
        out.append(Publish(fields["snapshot_seq"], fields["touch_bits"], p.frame_seq,
                           fields["pub_epoch"], dev, fit.to_host_ns(dev) if fit else None,
                           tio.PUBLISH_REASONS.get(fields["reason"], "other")))
    out.sort(key=lambda p: (p.seq, p.frame_seq))
    return out


def contiguous(prev, cur):
    """True when no touch publish can hide between two recorded ones."""
    if prev.kind == "frame" and cur.kind == "frame":
        return cur.frame_seq == prev.frame_seq + 1 and cur.pub_epoch == prev.pub_epoch
    if prev.kind == "frame":
        return cur.frame_seq == prev.frame_seq and (cur.pub_epoch - prev.pub_epoch) % 256 == 1
    if cur.kind == "frame":
        return cur.frame_seq == prev.frame_seq + 1 and cur.pub_epoch == prev.pub_epoch
    return cur.frame_seq == prev.frame_seq and (cur.pub_epoch - prev.pub_epoch) % 256 == 1


def edges(seg, pubs):
    out = []
    for prev, cur in zip(pubs, pubs[1:]):
        changed = prev.bits ^ cur.bits
        if not changed:
            continue
        ok = contiguous(prev, cur)
        for logical in range(zones.ZONE_COUNT):
            if changed >> logical & 1:
                out.append(Edge(seg.source, seg.index, logical, ON if cur.bits >> logical & 1 else OFF,
                                cur, prev, ok))
    return out


@dataclass
class Mode1Join:
    matched: int = 0
    mismatched: list = field(default_factory=list)     # (Mode1Report, Publish)
    ambiguous: int = 0
    outside: int = 0
    latency_us: list = field(default_factory=list)     # host arrival - decision


def join_mode1(mode1_reports, pubs):
    """J-MI05 for one source and boot: mode-1 reports whose snapshot_seq falls
    into the recorded publishes' range."""
    result = Mode1Join()
    if not pubs:
        result.outside = len(mode1_reports)
        return result
    seqs = [p.seq for p in pubs]
    first_carry = {}
    for m in mode1_reports:
        i = bisect_right(seqs, m.snapshot_seq) - 1
        if i < 0 or (i == len(pubs) - 1 and m.snapshot_seq > pubs[-1].seq + 4):
            result.outside += 1
            continue
        if i + 1 < len(pubs) and not contiguous(pubs[i], pubs[i + 1]):
            result.ambiguous += 1
            continue
        p = pubs[i]
        if m.touch_bits == p.bits:
            result.matched += 1
            if p.host_ns is not None and i not in first_carry:
                first_carry[i] = m.host_ns
        else:
            result.mismatched.append((m, p))
    # Delivery latency: decision to the FIRST mode-1 report that carries the
    # publish; later reports repeat it every 5 ms until the next publish.
    result.latency_us = [(host - pubs[i].host_ns) / 1000.0 for i, host in sorted(first_carry.items())]
    return result


def mode1_for_segment(capture, seg):
    """Mode-1 reports of this source that arrived during the boot segment."""
    reports = capture.mode1.get(seg.source, [])
    if not seg.reports:
        return []
    lo, hi = seg.reports[0].host_ns - 2_000_000_000, seg.reports[-1].host_ns + 2_000_000_000
    return [m for m in reports if lo <= m.host_ns <= hi]


# --------------------------------------------------------------------------
# J5 / J6: raw and state around an edge


def frame_configs(seg):
    """frame_seq -> the CFG set in force for that frame (cached on the segment)."""
    cached = getattr(seg, "_frame_configs", None)
    if cached is None:
        cached = {}
        for fs, frame in seg.frames.items():
            cfg = seg.config_for(fs, frame.epochs[2])
            if cfg is not None:
                cached[fs] = cfg
        seg._frame_configs = cached
    return cached


def zone_deltas(seg, states, logical):
    """frame_seq -> the value the firmware compared with the zone's threshold
    on that frame, from the replayed states:
    - A/D (hold machine): raw - baseline before the frame while idle, raw -
      freeze while a hold is active or confirming its release;
    - B/C/E: raw - baseline AFTER the frame. capsense_process_standard_block
      moves the baseline 20 % toward raw first (below the block's variance
      limit) and compares what is left, so raw - baseline before would read
      1.25x the firmware's variance.
    A zero baseline is the first frame after a reset: the firmware takes raw as
    the baseline, so the value is 0. Cached per segment, state set and zone:
    the analyses ask repeatedly."""
    cache = seg.__dict__.setdefault("_zone_deltas", {})
    key = (id(states), logical)
    hit = cache.get(key)
    if hit is not None and hit[0] is states and hit[1] == len(states):
        return hit[2]
    configs = frame_configs(seg)
    h = zones.hold_index(logical)
    out = {}
    for fs in sorted(seg.frames):
        state = states.get(fs) if h is None else states.get(fs - 1)
        if state is None:
            continue
        frame = seg.frames[fs]
        cfg = configs.get(fs)
        if cfg is None:
            continue
        ch = cfg.sheet[logical]
        ref = tio.u16(state, tio.CKPT_BASELINE + 2 * ch)
        if h is not None and ref and state[tio.CKPT_HOLDS + 9 * h] != 0:
            ref = tio.u16(state, tio.CKPT_FREEZE + 2 * ch)
        out[fs] = frame.raw[ch] - ref if ref else 0
    # holding `states` keeps its id from being reused by another dict
    cache[key] = (states, len(states), out)
    return out


def robust_sigma(values):
    if not values:
        return 0.0
    ordered = sorted(values)
    med = ordered[len(ordered) // 2]
    dev = sorted(abs(v - med) for v in values)
    return 1.4826 * dev[len(dev) // 2]


@dataclass
class Bracket:
    edge: Edge
    below_fs: int | None
    above_fs: int | None
    level: float
    peak: float
    lag_frames: int | None      # frames from the physical rise to the firmware edge


def onset_brackets(seg, edge_list, states):
    """J6: for each ON edge, the last frame below max(3 sigma_idle, 0.15 peak)
    and the frame after it bracket the physical onset."""
    out = []
    by_zone = {}
    for e in edge_list:
        if e.kind == ON and e.publish.kind == "frame":
            by_zone.setdefault(e.logical, []).append(e)
    for logical, zone_edges in by_zone.items():
        deltas = zone_deltas(seg, states, logical)
        if not deltas:
            continue
        idle = [d for fs, d in deltas.items() if not seg.frames[fs].bits >> logical & 1]
        sigma = robust_sigma(idle)
        for e in zone_edges:
            k = e.publish.frame_seq
            peak = max((deltas.get(fs, 0) for fs in range(k, k + 40) if fs in deltas
                        and seg.frames[fs].bits >> logical & 1), default=deltas.get(k, 0))
            level = max(3 * sigma, 0.15 * peak)
            below = None
            fs = k
            while fs in deltas and fs > k - 40:
                if deltas[fs] < level:
                    below = fs
                    break
                fs -= 1
            above = below + 1 if below is not None else None
            out.append(Bracket(e, below, above, level, peak,
                               (k - above) if above is not None else None))
    return out


# --------------------------------------------------------------------------
# Game side


def host_ns_of(game, ev):
    return game.ns(ev.tick)


def j1_notes(game):
    """(player, note index) -> {"judge": NoteJudge, "head": HoldHead, "scores":
    [ScoreResult], "first": first non-ghost FIRST_WRITE ScoreResult}."""
    notes = {}
    for ev in game.kind(aq.NOTE_JUDGE):
        notes.setdefault((ev.player, ev.a), {"scores": []})["judge"] = ev
    for ev in game.kind(aq.HOLD_HEAD):
        notes.setdefault((ev.player, ev.a), {"scores": []})["head"] = ev
    for ev in game.kind(aq.SCORE_RESULT):
        if ev.flags & aq.SR_GHOST or ev.e == aq.GHOST_USER_TYPE or ev.player > 1:
            continue
        entry = notes.setdefault((ev.player, ev.a), {"scores": []})
        entry["scores"].append(ev)
        if ev.flags & aq.SR_FIRST_WRITE and "first" not in entry:
            entry["first"] = ev
    return notes


def j2_ingame(game):
    """InGame at frame f against the GameLog (TpLog) of frame f-1: the panel
    push the game judges on is the previous frame's trigger. Returns counts of
    InGame push bits explained and unexplained."""
    logs = {}
    for ev in game.kind(aq.GAME_LOG):
        logs[(ev.player, ev.frame)] = ev
    explained = unexplained = 0
    for ev in game.kind(aq.IN_GAME):
        if not ev.mask0:
            continue
        prev = logs.get((ev.player, ev.frame - 1))
        if prev is None:
            unexplained += 1
            continue
        triggered = prev.mask1 & ~prev.mask2
        if ev.mask0 & ~triggered & ((1 << 34) - 1):
            unexplained += 1
        else:
            explained += 1
    return {"explained": explained, "unexplained": unexplained}


def j3_batches(game):
    """TpLog <-> SerialBatch: the batches of a player since its previous
    accepted frame, whose OR must be inside the accepted TpNow."""
    batches = {}
    for ev in game.kind(aq.SERIAL_BATCH):
        batches.setdefault(ev.player, []).append(ev)
    last = {}
    ok = bad = 0
    for ev in game.kind(aq.GAME_LOG):
        if not ev.a:
            continue
        player_batches = batches.get(ev.player, [])
        lo = last.get(ev.player, -1)
        merged = 0
        for b in player_batches:
            if lo < b.tick <= ev.tick:
                merged |= b.mask0
        last[ev.player] = ev.tick
        if merged & ~ev.mask0:
            bad += 1
        else:
            ok += 1
    return {"consistent": ok, "inconsistent": bad}


@dataclass
class BatchJoin:
    player: int
    logical: int
    batch_tick: int
    edge: Edge | None
    latency_us: float | None
    ambiguous: bool = False


def batch_rises(game):
    """(player, logical, batch event) for every bit that rises between two
    consecutive recorded batches of a player."""
    prev = {}
    out = []
    for ev in game.kind(aq.SERIAL_BATCH):
        before = prev.get(ev.player, 0)
        rising = ev.mask0 & ~before
        for logical in range(zones.ZONE_COUNT):
            if rising >> logical & 1:
                out.append((ev.player, logical, ev))
        prev[ev.player] = ev.mask0
    return out


def j4_batches_to_firmware(game, source_edges, max_lag_ms=60.0, min_lag_us=0.0):
    """Each rising batch bit -> the latest firmware ON edge of that zone with
    host time <= batch time - L_min, within max_lag. A second candidate within
    one PSoC frame flags the join ambiguous."""
    on_edges = {}
    for e in source_edges:
        if e.kind == ON and e.publish.host_ns is not None:
            on_edges.setdefault(e.logical, []).append(e)
    for lst in on_edges.values():
        lst.sort(key=lambda e: e.publish.host_ns)
    joins = []
    for player, logical, ev in batch_rises(game):
        t = game.ns(ev.tick)
        cands = [e for e in on_edges.get(logical, [])
                 if t - max_lag_ms * 1e6 <= e.publish.host_ns <= t - min_lag_us * 1000]
        if not cands:
            joins.append(BatchJoin(player, logical, ev.tick, None, None))
            continue
        best = cands[-1]
        ambiguous = len(cands) > 1 and best.publish.host_ns - cands[-2].publish.host_ns < 40e6
        joins.append(BatchJoin(player, logical, ev.tick, best, (t - best.publish.host_ns) / 1000.0,
                               ambiguous))
    return joins


def assign_boards(game, edges_by_source):
    """Board -> player by edge agreement (the PID is only a prior): for every
    source and player, the share of the player's rising batch bits that a
    firmware ON edge of the source explains within 60 ms."""
    scores = {}
    for source, source_edges in edges_by_source.items():
        joins = j4_batches_to_firmware(game, source_edges)
        for player in {j.player for j in joins}:
            mine = [j for j in joins if j.player == player]
            hit = sum(1 for j in mine if j.edge is not None)
            scores[(source, player)] = (hit / len(mine)) if mine else 0.0
    assignment = {}
    for (source, player), score in sorted(scores.items(), key=lambda kv: -kv[1]):
        if score >= 0.5 and source not in assignment and player not in assignment.values():
            assignment[source] = player
    return assignment, scores


def chart_to_tick(clock, chart_ms):
    """Inverse of ChartClock.chart_ms on the piece covering chart_ms."""
    best = None
    for first, last, origin, gap in clock.pieces:
        tick = origin + (chart_ms - gap) * clock.frequency / 1000.0
        if best is None or first <= tick:
            best = tick
    return best
