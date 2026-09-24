"""Reader for the AquaMai [Utils.InputTrace] per-song export (schema 1).

Layout: .analysis/touch-trace-2026-09-24/contract/aquamai_export_format.md,
written by AquaMai.Mods/Utils/InputTrace/InputTraceExport.cs. A session folder
holds events.bin(.gz) (64-byte header + 100-byte records), raw.bin(.gz) (the
payload arena of device records), chart.json(.gz) and metadata.json.

Device records (kind 60 DevReport, 61 DevMode1) carry the verbatim MI_05
report as payload; the payload is authoritative, so they go through the same
trace_io decoder as a bench capture, keyed by AquaMai's source index.
Everything else becomes Event objects sorted by (tick, order).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import gzip
import json
import math
from pathlib import Path
import struct

from . import trace_io as tio

MAGIC = b"AQMITR01"
SCHEMA_VERSION = 1
HEADER = struct.Struct("<8sIIqqqIIIqI")          # 64 bytes
RECORD = struct.Struct("<qq4Qi9iiH6B")           # 100 bytes
assert HEADER.size == 64 and RECORD.size == 100

MARKER, FRAME_CLOCK = 32, 33
SERIAL_BATCH, GAME_LOG, IN_GAME = 40, 41, 42
NOTE_JUDGE, HOLD_HEAD, SCORE_RESULT, SLIDE_CHECK, SLIDE_RESULT = 52, 53, 54, 55, 56
DEV_REPORT, DEV_MODE1, DEV_STATUS, LEASE_WRITE = 60, 61, 62, 63
KIND_NAMES = {MARKER: "Marker", FRAME_CLOCK: "FrameClock", SERIAL_BATCH: "SerialBatch",
              GAME_LOG: "GameLog", IN_GAME: "InGame", NOTE_JUDGE: "NoteJudge",
              HOLD_HEAD: "HoldHead", SCORE_RESULT: "ScoreResult", SLIDE_CHECK: "SlideCheck",
              SLIDE_RESULT: "SlideResult", DEV_REPORT: "DevReport", DEV_MODE1: "DevMode1",
              DEV_STATUS: "DevStatus", LEASE_WRITE: "LeaseWrite"}
MARKER_CODES = {1: "start", 2: "stop", 3: "flag", 4: "pause", 5: "resume", 6: "buffer_full"}
DEV_STATUS_CODES = {1: "opened", 2: "closed", 3: "read_error", 4: "trace_detected",
                    5: "link_down", 6: "trace_unsupported", 7: "reconnect", 8: "role_change",
                    9: "present", 10: "open_failed", 11: "lease_writer_open_failed"}
TIMING_NAMES = ("TooFast", "FastGood", "FastGreat3rd", "FastGreat2nd", "FastGreat",
                "FastPerfect2nd", "FastPerfect", "Critical", "LatePerfect", "LatePerfect2nd",
                "LateGreat", "LateGreat2nd", "LateGreat3rd", "LateGood", "TooLate", "End")
TOO_FAST, TOO_LATE, TIMING_END = 0, 14, 15
NOTE_CLASSES = {1: "TapNote", 2: "BreakNote", 3: "StarNote", 4: "BreakStarNote", 5: "HoldNote",
                6: "BreakHoldNote", 7: "TouchNoteB", 8: "TouchNoteC", 9: "TouchHoldC",
                10: "SlideRoot", 11: "SlideFan"}
# ScoreResult flags
SR_FIRST_WRITE, SR_TRACK_SKIP, SR_FORCE, SR_CHAIN, SR_GHOST = 0x01, 0x02, 0x04, 0x08, 0x10
GHOST_USER_TYPE = 5
# NoteJudge flags
NJ_CHAIN, NJ_FORCE, NJ_AUTOPLAY, NJ_EACH, NJ_BODY_ON, NJ_SLIDE = 0x01, 0x02, 0x04, 0x08, 0x10, 0x20
# events.bin header flags
EVENTS_DROPPED, RAW_DROPPED, SYNTHETIC = 0x01, 0x02, 0x04
FIELDS = ("tick", "order", "mask0", "mask1", "mask2", "mask3", "frame",
          "a", "b", "c", "d", "e", "f", "g", "h", "i", "raw_offset", "raw_len",
          "kind", "player", "protocol", "id", "flags", "pad")


def f32(bits):
    """F2I pattern (signed int32) -> float."""
    return struct.unpack("<f", struct.pack("<I", bits & 0xFFFFFFFF))[0]


def i2f_bits(value):
    return struct.unpack("<i", struct.pack("<f", value))[0]


def round_f32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def ulp_f32(value):
    if value == 0:
        return 2.0 ** -149
    return 2.0 ** (math.floor(math.log2(abs(value))) - 23)


class Event:
    __slots__ = FIELDS

    def __init__(self, values):
        for name, value in zip(FIELDS, values):
            setattr(self, name, value)

    @property
    def kind_name(self):
        return KIND_NAMES.get(self.kind, str(self.kind))

    def u(self, name):
        """A counter stored in a..i as the 32-bit pattern of an unsigned value."""
        return getattr(self, name) & 0xFFFFFFFF

    def pack(self):
        return RECORD.pack(*(getattr(self, name) for name in FIELDS))


def make_event(**values):
    base = dict.fromkeys(FIELDS, 0)
    base.update(frame=-1, raw_offset=-1)
    base.update(values)
    return Event(tuple(base[name] for name in FIELDS))


@dataclass
class GameTrace:
    header: dict
    events: list                      # non-device records, sorted by (tick, order)
    metadata: dict = field(default_factory=dict)
    chart: dict | None = None
    by_kind: dict = field(default_factory=dict)

    @property
    def frequency(self):
        return self.header["frequency"]

    def ns(self, tick):
        return tick * 1_000_000_000 // self.frequency

    def kind(self, kind):
        return self.by_kind.get(kind, [])


def _read_maybe_gz(folder, name):
    for candidate, opener in ((folder / (name + ".gz"), gzip.open), (folder / name, open)):
        if candidate.exists():
            with opener(candidate, "rb") as stream:
                return stream.read()
    return None


def load(folder):
    folder = Path(folder)
    data = _read_maybe_gz(folder, "events.bin")
    if data is None:
        raise tio.TraceFormatError(f"{folder}: no events.bin(.gz)")
    fields = HEADER.unpack_from(data, 0)
    header = dict(zip(("magic", "header_size", "record_size", "frequency", "start_tick",
                       "stop_tick", "count", "raw_bytes", "flags", "first_drop_tick",
                       "buffer_record_count"), fields))
    if header["magic"] != MAGIC:
        raise tio.TraceFormatError(f"{folder}: events.bin magic {header['magic']!r}")
    if header["record_size"] < RECORD.size:
        raise tio.TraceFormatError(f"{folder}: record_size {header['record_size']} < 100")
    raw = _read_maybe_gz(folder, "raw.bin") or b""
    meta_path = folder / "metadata.json"
    metadata = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
    chart_blob = _read_maybe_gz(folder, "chart.json")
    chart = json.loads(chart_blob.decode("utf-8")) if chart_blob else None
    # The record layout, the kind numbers and the chart keys are schema 1's.
    for name, doc in (("metadata.json", metadata if meta_path.exists() else None), ("chart.json", chart)):
        if doc is not None and doc.get("schema_version") != SCHEMA_VERSION:
            raise tio.UnsupportedFormatError(f"{folder}: {name} schema_version "
                                             f"{doc.get('schema_version')!r} (this tool reads {SCHEMA_VERSION})")

    capture = tio.Capture(origin="aquamai", path=str(folder), header=header)
    events = []
    size, offset = header["record_size"], header["header_size"]
    available = (len(data) - offset) // size
    if available < header["count"]:
        capture.problems.append(f"events.bin holds {available} of {header['count']} records")
    freq = header["frequency"]
    device = []
    for index in range(min(available, header["count"])):
        ev = Event(RECORD.unpack_from(data, offset + index * size))
        if ev.kind in (DEV_REPORT, DEV_MODE1):
            if ev.raw_offset < 0 or ev.raw_offset + ev.raw_len > len(raw):
                capture.problems.append(f"record {ev.order}: {ev.kind_name} payload missing")
                continue
            device.append(ev)
        else:
            events.append(ev)
    # Device records are reserved by several reader threads: arrival order is
    # tick order (then reservation order) per source.
    device.sort(key=lambda e: (e.tick, e.order))
    for ev in device:
        payload = raw[ev.raw_offset:ev.raw_offset + ev.raw_len]
        capture.add_report(payload, ev.tick * 1_000_000_000 // freq, source=ev.protocol)
    events.sort(key=lambda e: (e.tick, e.order))
    game = GameTrace(header=header, events=events, metadata=metadata, chart=chart)
    for ev in events:
        game.by_kind.setdefault(ev.kind, []).append(ev)
    capture.game = game
    return capture


def write(folder, header, events, raw=b"", chart=None, metadata=None, compress=True):
    """Write an export folder (tests and synthetic sessions). `header` needs
    frequency, start_tick, stop_tick; the rest is derived."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    hdr = dict(magic=MAGIC, header_size=64, record_size=100, frequency=10_000_000, start_tick=0,
               stop_tick=0, count=len(events), raw_bytes=len(raw), flags=0, first_drop_tick=0,
               buffer_record_count=len(events))
    hdr.update(header)
    blob = HEADER.pack(*(hdr[k] for k in ("magic", "header_size", "record_size", "frequency",
                                          "start_tick", "stop_tick", "count", "raw_bytes",
                                          "flags", "first_drop_tick", "buffer_record_count")))
    blob += b"".join(ev.pack() for ev in events)
    opener, suffix = (gzip.open, ".gz") if compress else (open, "")
    with opener(folder / ("events.bin" + suffix), "wb") as out:
        out.write(blob)
    with opener(folder / ("raw.bin" + suffix), "wb") as out:
        out.write(raw)
    if chart is not None:
        with opener(folder / ("chart.json" + suffix), "wb") as out:
            out.write(json.dumps(chart).encode("utf-8"))
    (folder / "metadata.json").write_text(json.dumps(metadata or {"schema_version": 1}),
                                          encoding="utf-8")


# --------------------------------------------------------------------------
# Game clock


@dataclass
class ChartClock:
    """H -> C: chart_ms(h) = _msecStartGap + (h - O) * 1000 / F per running
    segment, O = median(T - E) over the segment's FrameClock records."""
    frequency: int
    pieces: list                       # (first tick, last tick, origin, start_gap)
    checked: int = 0
    within: int = 0
    worst_ms: float = 0.0

    def chart_ms(self, tick):
        best = None
        for first, last, origin, gap in self.pieces:
            if tick >= first:
                best = (origin, gap)
        if best is None:
            if not self.pieces:
                return None
            best = self.pieces[0][2:]
        origin, gap = best
        return gap + (tick - origin) * 1000.0 / self.frequency


def chart_clock(game):
    """Build the chart clock and run the FrameClock recompute check: the
    game computes _curMSec = (float)((double)E'/F*1000.0) + _msecStartGap in
    float; recomputing it from E (read just before E') must land within
    max(2 ULP(_curMSec), 2 µs) of the recorded value."""
    freq = game.frequency
    clock = ChartClock(frequency=freq, pieces=[])
    segment = []
    last_gap = None

    def close():
        if segment:
            offsets = sorted(ev.tick - ev.mask0 for ev in segment)
            origin = offsets[len(offsets) // 2]
            clock.pieces.append((segment[0].tick, segment[-1].tick, origin, f32(segment[0].c)))

    for ev in game.kind(FRAME_CLOCK):
        running = ev.flags & 0x02 and ev.flags & 0x04
        if not running:
            close()
            segment = []
            continue
        gap = f32(ev.c)
        # A pause stops the note stopwatch while T runs on, so T - E jumps.
        if segment and (gap != last_gap or abs((ev.tick - ev.mask0)
                                               - (segment[-1].tick - segment[-1].mask0)) > freq // 1000):
            close()
            segment = []
        segment.append(ev)
        last_gap = gap
        cur = f32(ev.a)
        recomputed = round_f32(round_f32(ev.mask0 / freq * 1000.0) + gap)
        diff = abs(cur - recomputed)
        clock.checked += 1
        if diff <= max(2 * ulp_f32(cur), 0.002):
            clock.within += 1
        clock.worst_ms = max(clock.worst_ms, diff)
    close()
    return clock


def real_players(game):
    """Score lists 0/1 that are not the ghost."""
    players = set()
    for ev in game.kind(SCORE_RESULT):
        if ev.player in (0, 1) and not ev.flags & SR_GHOST and ev.e != GHOST_USER_TYPE:
            players.add(ev.player)
    return sorted(players)
