"""Readers and writers for the touch trace.

Three layers:
- the 64-byte MI_05 wire format (report id 0x31): mode 1 is the game-facing
  delta16 stream, mode 2 the trace (FRAME_A/B, PUBLISH, CFG_*, STATUS,
  CHECKPOINT parts); decode_report() and the encode_* functions are exact
  inverses, so tests can build captures the way the firmware would;
- the files that carry those reports: the bench capture written by
  scripts/touch_hid_monitor.py --trace (".mtrc.gz") and the AquaMai per-song
  export (a folder with events.bin.gz, raw.bin.gz, chart.json.gz, metadata.json);
- assembly: one Capture holds every source's reports in host arrival order;
  segments() splits a source by MCU boot and pairs the records of each
  published frame, CFG set and checkpoint by frame_seq.

Pure Python on purpose: the host test suite runs on a bare CI python3.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import gzip
import json
from pathlib import Path
import struct

REPORT_ID = 0x31
REPORT_SIZE = 64
MODE_DELTA16 = 1
MODE_TRACE = 2
FAMILY_VERSION = 1
TRACE_FORMAT = 1

FRAME_A, FRAME_B, PUBLISH = 0x10, 0x11, 0x12
CFG_ID, CFG_SHEET, CFG_THR_A, CFG_THR_B, CFG_CONST = 0x20, 0x21, 0x22, 0x23, 0x24
STATUS = 0x28
CKPT_BASE = 0x30
CKPT_PARTS = 6
CKPT_PART_SIZE = 48
CKPT_SIZE = CKPT_PARTS * CKPT_PART_SIZE          # 288
CFG_KINDS = (CFG_ID, CFG_SHEET, CFG_THR_A, CFG_THR_B, CFG_CONST)
KIND_NAMES = {FRAME_A: "FRAME_A", FRAME_B: "FRAME_B", PUBLISH: "PUBLISH",
              CFG_ID: "CFG_ID", CFG_SHEET: "CFG_SHEET", CFG_THR_A: "CFG_THR_A",
              CFG_THR_B: "CFG_THR_B", CFG_CONST: "CFG_CONST", STATUS: "STATUS",
              **{CKPT_BASE + k: f"CKPT_{k}" for k in range(CKPT_PARTS)}}

# FRAME_B byte 50
FLAG_PROTOCOL_MASK = 0x03
FLAG_LEASE_FIRST = 0x04
FLAG_CFG_PRECEDES = 0x08
FLAG_CKPT_AFTER = 0x10
FLAG_RECORDS_LOST = 0x20
FLAG_SYNC = 0x40
FLAG_SIM = 0x80
# FRAME_B byte 57, stamped by UsbTx at submit (bit 5 is a firmware addition to
# the spec: the separate CDC heartbeat latch)
GAME_PATH_BITS = {0x01: "debug", 0x02: "raw34", 0x04: "heartbeat", 0x08: "touch_scan",
                  0x10: "benchmark_quiet", 0x20: "cdc_heartbeat"}
# CFG_ID byte 27. Bit 4 is a firmware addition: without it, bit 0 = 0 means
# "unknown", not "clean".
ID_FLAG_DIRTY, ID_FLAG_SIM, ID_FLAG_ALGO_HASH, ID_FLAG_VERSION_TRUNCATED = 0x01, 0x02, 0x04, 0x08
ID_FLAG_DIRTY_KNOWN = 0x10
# CFG_SHEET byte 52
SYNC_REASONS = {0x01: "lease_start", 0x02: "resync", 0x04: "config_change", 0x08: "loss"}
# PUBLISH byte 16
PUBLISH_REASONS = {1: "stale", 2: "reset"}

# CFG_CONST order: the exact macro names of Core/Inc/capsense_internal.h.
CFG_CONST_NAMES = (
    "CAPSENSE_BASELINE_VARIANCE_A", "CAPSENSE_BASELINE_VARIANCE_B",
    "CAPSENSE_BASELINE_VARIANCE_C", "CAPSENSE_BASELINE_VARIANCE_E",
    "CAPSENSE_BASELINE_COOLDOWN_FRAMES", "CAPSENSE_BASELINE_RISE_MARGIN",
    "CAPSENSE_BASELINE_RISE_NUMERATOR", "CAPSENSE_BASELINE_RISE_DENOMINATOR",
    "CAPSENSE_BASELINE_FALL_NUMERATOR", "CAPSENSE_BASELINE_FALL_DENOMINATOR",
    "CAPSENSE_TOUCH_ENTER_CONFIRM_SAMPLES", "CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES",
    "CAPSENSE_LONG_HOLD_RELEASE_CONFIRM_SAMPLES", "CAPSENSE_LONG_HOLD_PROTECT_DURATION",
    "CAPSENSE_POST_RELEASE_INHIBIT_FRAMES", "CAPSENSE_SHORT_RELEASE_NUMERATOR",
    "CAPSENSE_SHORT_RELEASE_DENOMINATOR", "CAPSENSE_DYNAMIC_FOLLOW_RISE_NUMERATOR",
    "CAPSENSE_DYNAMIC_FOLLOW_RISE_DENOMINATOR", "CAPSENSE_DYNAMIC_FOLLOW_FALL_NUMERATOR",
    "CAPSENSE_DYNAMIC_FOLLOW_FALL_DENOMINATOR", "CAPSENSE_DYNAMIC_FOLLOW_CAP_NUMERATOR",
    "CAPSENSE_DYNAMIC_FOLLOW_CAP_DENOMINATOR", "CAPSENSE_LINK_STALE_RELEASE_MS",
)

# CHECKPOINT payload layout (the replay fixture uses the same one)
CKPT_BASELINE, CKPT_FREEZE, CKPT_HOLDS, CKPT_BITS, CKPT_EPOCHS = 0, 68, 136, 280, 285
CKPT_HOLD_FIELDS = ("state", "enter_confirm", "release_confirm", "rearm_confirm",
                    "baseline_cooldown", "duration", "peak_envelope")
CKPT_COMPARED = CKPT_EPOCHS   # bytes [0, 285) are algorithm state

U32 = 1 << 32

BENCH_MAGIC = b"MAITRC01"


class TraceFormatError(ValueError):
    pass


class UnsupportedFormatError(TraceFormatError):
    """A well-formed report or file of a format version this tool does not
    read: decoding it with version-1 offsets would give wrong values silently."""


def u16(buf, off):
    return buf[off] | buf[off + 1] << 8


def u32(buf, off):
    return buf[off] | buf[off + 1] << 8 | buf[off + 2] << 16 | buf[off + 3] << 24


def u16s(buf, off, count):
    return tuple(u16(buf, off + 2 * i) for i in range(count))


def pack_bits(indexes):
    mask = 0
    for i in indexes:
        mask |= 1 << i
    return mask


def bits_from_status(status):
    """touch_status[34] (0/1 values) -> int mask."""
    return pack_bits(i for i, v in enumerate(status) if v)


def bits_bytes(mask):
    return int(mask).to_bytes(5, "little")


# --------------------------------------------------------------------------
# Wire format: decode


@dataclass(slots=True)
class TraceReport:
    """One mode-2 report. `fields` holds the kind-specific values."""
    kind: int
    trace_seq: int
    trace_format: int
    frame_seq: int
    send_us: int
    fields: dict
    raw: bytes
    host_ns: int = 0
    source: int = 0
    index: int = 0              # arrival order within its source

    @property
    def kind_name(self):
        return KIND_NAMES.get(self.kind, f"0x{self.kind:02x}")


@dataclass(slots=True)
class Mode1Report:
    stream_seq: int
    part: int
    part_count: int
    first_logical: int
    values: tuple
    tick_ms: int
    flags: int
    link_flags: int
    link_protocol: int
    touch_bits: int
    dropped_frames: int
    snapshot_seq: int
    frame_interval_ms: int
    raw: bytes
    host_ns: int = 0
    source: int = 0


def report_mode(buf):
    if len(buf) < 8 or buf[0] != REPORT_ID:
        return None
    return buf[2]


def decode_mode1(buf, host_ns=0, source=0):
    if report_mode(buf) != MODE_DELTA16 or len(buf) < REPORT_SIZE:
        return None
    count = buf[7]
    return Mode1Report(
        stream_seq=buf[3], part=buf[4], part_count=buf[5], first_logical=buf[6],
        values=u16s(buf, 16, min(count, 17)), tick_ms=u32(buf, 8), flags=buf[12],
        link_flags=buf[13], link_protocol=buf[14],
        touch_bits=int.from_bytes(bytes(buf[50:55]), "little"),
        dropped_frames=u16(buf, 55), snapshot_seq=u32(buf, 57),
        frame_interval_ms=u16(buf, 61), raw=bytes(buf[:REPORT_SIZE]),
        host_ns=host_ns, source=source)


def _decode_fields(kind, b):
    if kind == FRAME_A:
        return {"raw_lo": u16s(b, 16, 24)}
    if kind == FRAME_B:
        return {"raw_hi": u16s(b, 16, 10), "rx_us": u32(b, 36),
                "touch_bits": int.from_bytes(bytes(b[40:45]), "little"),
                "publish_delay_us": u16(b, 45), "reset_epoch": b[47], "stale_epoch": b[48],
                "config_epoch": b[49], "flags": b[50], "isr_frames": u16(b, 51),
                "snapshot_seq": u32(b, 53), "game_path": b[57], "lease_epoch": b[58],
                "boot_id16": u16(b, 59), "pub_epoch": b[61], "send_fn": u16(b, 62)}
    if kind == PUBLISH:
        return {"reason": b[16], "pub_epoch": b[17], "snapshot_seq": u32(b, 18),
                "touch_bits": int.from_bytes(bytes(b[22:27]), "little"),
                "publish_us": u32(b, 27), "reset_epoch": b[31], "stale_epoch": b[32]}
    if kind == CFG_ID:
        return {"git_hash": bytes(b[16:24]).decode("ascii", "replace").rstrip("\0"),
                "version": (b[24], b[25], b[26]), "id_flags": b[27], "crc32": u32(b, 28),
                "algo_hash": u32(b, 32), "boot_id": u32(b, 36),
                "version_string": bytes(b[40:64]).split(b"\0", 1)[0].decode("utf-8", "replace")}
    if kind == CFG_SHEET:
        return {"sheet": tuple(b[16:50]), "config_epoch": b[50], "lease_epoch": b[51],
                "sync_reason": b[52], "protocol_version": b[53],
                "legacy_payload_offset": b[54], "protocol_hint": b[55]}
    if kind == CFG_THR_A:
        return {"thr_lo": u16s(b, 16, 24)}
    if kind == CFG_THR_B:
        return {"thr_hi": u16s(b, 16, 10), "config_epoch": b[36]}
    if kind == CFG_CONST:
        return {"consts": u16s(b, 16, len(CFG_CONST_NAMES))}
    if kind == STATUS:
        return {"uptime_ms": u32(b, 16), "isr_frame_counter": u32(b, 20),
                "ring_drop_total": u16(b, 24), "trace_abort_total": u16(b, 26),
                "mode1_deferred_total": u16(b, 28), "mode1_stale_after_trace": u16(b, 30),
                "ckpt_skipped_total": u16(b, 32), "frames_suppressed_total": u16(b, 34),
                "mi05_stale_drop": u16(b, 36), "mi05_touch_abort": u16(b, 38),
                "mi05_dropped_frames": u16(b, 40), "boot_id": u32(b, 42),
                "last_touch_seq": u32(b, 46), "reset_epoch": b[50], "stale_epoch": b[51],
                "pub_epoch": b[52], "config_epoch": b[53], "lease_epoch": b[54],
                "ckpt_period": b[55], "ring_high_water": b[56], "sync_state": b[57],
                "publish_marker_drop": b[58], "link_flags": b[59]}
    if CKPT_BASE <= kind < CKPT_BASE + CKPT_PARTS:
        return {"part": kind - CKPT_BASE, "data": bytes(b[16:64])}
    return {}


def decode_report(buf, host_ns=0, source=0):
    """A mode-2 report, or None for anything else (mode 1 included). Raises
    TraceFormatError for a mode-2 report that breaks the fixed header and
    UnsupportedFormatError for another trace_format (byte 6)."""
    if report_mode(buf) != MODE_TRACE:
        return None
    if len(buf) < REPORT_SIZE:
        raise TraceFormatError(f"mode-2 report of {len(buf)} bytes")
    if buf[1] != FAMILY_VERSION or buf[5] != 0 or buf[7] != 0:
        raise TraceFormatError(f"mode-2 report header {bytes(buf[:8]).hex()} breaks the byte 1/5/7 rules")
    if buf[6] != TRACE_FORMAT:
        raise UnsupportedFormatError(f"trace_format {buf[6]} (this tool reads {TRACE_FORMAT})")
    kind = buf[3]
    return TraceReport(kind=kind, trace_seq=buf[4], trace_format=buf[6], frame_seq=u32(buf, 8),
                       send_us=u32(buf, 12), fields=_decode_fields(kind, buf),
                       raw=bytes(buf[:REPORT_SIZE]), host_ns=host_ns, source=source)


def boot_id16_of(report):
    """The boot identity a report carries (low 16 bits), or None."""
    f = report.fields
    if report.kind == FRAME_B:
        return f["boot_id16"]
    if report.kind in (CFG_ID, STATUS):
        return f["boot_id"] & 0xFFFF
    return None


# --------------------------------------------------------------------------
# Wire format: encode (tests and synthetic captures)


def _p16(values):
    return b"".join(struct.pack("<H", v & 0xFFFF) for v in values)


def encode_report(kind, trace_seq, frame_seq, send_us, body):
    """Header + a 48-byte body at offsets 16..63."""
    if len(body) > 48:
        raise ValueError("body longer than 48 bytes")
    head = bytes([REPORT_ID, FAMILY_VERSION, MODE_TRACE, kind, trace_seq & 0xFF, 0,
                  TRACE_FORMAT, 0])
    return head + struct.pack("<II", frame_seq % U32, send_us % U32) + body.ljust(48, b"\0")


def body_frame_a(raw):
    return _p16(raw[:24])


def body_frame_b(raw, rx_us, touch_bits, publish_delay_us=0, reset_epoch=0, stale_epoch=0,
                 config_epoch=0, flags=0, isr_frames=0, snapshot_seq=0, game_path=0,
                 lease_epoch=1, boot_id=1, pub_epoch=0, send_fn=0):
    return (_p16(raw[24:34]) + struct.pack("<I", rx_us % U32) + bits_bytes(touch_bits)
            + struct.pack("<HBBBBHIBBHBH", min(publish_delay_us, 0xFFFF), reset_epoch & 0xFF,
                          stale_epoch & 0xFF, config_epoch & 0xFF, flags & 0xFF,
                          isr_frames & 0xFFFF, snapshot_seq % U32, game_path & 0xFF,
                          lease_epoch & 0xFF, boot_id & 0xFFFF, pub_epoch & 0xFF,
                          send_fn & 0x3FFF))


def body_publish(reason, pub_epoch, snapshot_seq, touch_bits, publish_us, reset_epoch=0,
                 stale_epoch=0):
    return (struct.pack("<BBI", reason, pub_epoch & 0xFF, snapshot_seq % U32)
            + bits_bytes(touch_bits)
            + struct.pack("<IBB", publish_us % U32, reset_epoch & 0xFF, stale_epoch & 0xFF))


def body_cfg_id(git_hash="00000000", version=(0, 0, 0), id_flags=0, crc32=0, algo_hash=0,
                boot_id=1, version_string=""):
    text = version_string.encode("utf-8")
    if len(text) > 24:
        text, id_flags = text[:24], id_flags | ID_FLAG_VERSION_TRUNCATED
    return (git_hash.encode("ascii")[:8].ljust(8, b"\0") + bytes(version)
            + struct.pack("<BIII", id_flags, crc32 % U32, algo_hash % U32, boot_id % U32)
            + text.ljust(24, b"\0"))


def body_cfg_sheet(sheet, config_epoch=0, lease_epoch=1, sync_reason=0, protocol_version=1,
                   legacy_payload_offset=0, protocol_hint=0):
    return bytes(sheet) + bytes([config_epoch & 0xFF, lease_epoch & 0xFF, sync_reason,
                                 protocol_version, legacy_payload_offset, protocol_hint])


def body_thr_a(thr):
    return _p16(thr[:24])


def body_thr_b(thr, config_epoch=0):
    return _p16(thr[24:34]) + bytes([config_epoch & 0xFF])


def body_cfg_const(values):
    return _p16(values)


def body_status(uptime_ms=0, isr_frame_counter=0, ring_drop_total=0, trace_abort_total=0,
                mode1_deferred_total=0, mode1_stale_after_trace=0, ckpt_skipped_total=0,
                frames_suppressed_total=0, mi05_stale_drop=0, mi05_touch_abort=0,
                mi05_dropped_frames=0, boot_id=1, last_touch_seq=0, reset_epoch=0,
                stale_epoch=0, pub_epoch=0, config_epoch=0, lease_epoch=1, ckpt_period=64,
                ring_high_water=0, sync_state=0, publish_marker_drop=0, link_flags=0):
    return struct.pack("<II9HII10B", uptime_ms % U32, isr_frame_counter % U32,
                       *(v & 0xFFFF for v in (ring_drop_total, trace_abort_total,
                                              mode1_deferred_total, mode1_stale_after_trace,
                                              ckpt_skipped_total, frames_suppressed_total,
                                              mi05_stale_drop, mi05_touch_abort,
                                              mi05_dropped_frames)),
                       boot_id % U32, last_touch_seq % U32,
                       *(v & 0xFF for v in (reset_epoch, stale_epoch, pub_epoch, config_epoch,
                                            lease_epoch, ckpt_period, ring_high_water,
                                            sync_state, publish_marker_drop, link_flags)))


def body_ckpt_part(payload, part):
    return bytes(payload[CKPT_PART_SIZE * part:CKPT_PART_SIZE * (part + 1)])


def encode_mode1(stream_seq, part, values17, tick_ms, touch_bits, snapshot_seq, flags=0x07,
                 link_flags=0, link_protocol=1, dropped_frames=0, frame_interval_ms=5):
    head = bytes([REPORT_ID, 1, MODE_DELTA16, stream_seq & 0xFF, part, 2, 17 * part, 17])
    return (head + struct.pack("<IBBBB", tick_ms % U32, flags, link_flags, link_protocol, 0)
            + _p16(values17) + bits_bytes(touch_bits)
            + struct.pack("<HIHB", dropped_frames & 0xFFFF, snapshot_seq % U32,
                          frame_interval_ms & 0xFFFF, 0))


# --------------------------------------------------------------------------
# Files


@dataclass
class Capture:
    """Everything one file holds, before assembly. Reports of each source are
    in host arrival order; host times are ns in the capture's own clock."""
    origin: str                                   # "bench" | "aquamai"
    path: str
    header: dict
    reports: dict = field(default_factory=dict)   # source -> [TraceReport]
    mode1: dict = field(default_factory=dict)     # source -> [Mode1Report]
    game: object = None                           # aquamai.GameTrace
    problems: list = field(default_factory=list)
    unsupported: dict = field(default_factory=dict)   # description -> reports

    def add_report(self, buf, host_ns, source=0):
        mode = report_mode(buf)
        if mode == MODE_TRACE:
            try:
                report = decode_report(buf, host_ns, source)
            except UnsupportedFormatError as exc:
                self.unsupported[str(exc)] = self.unsupported.get(str(exc), 0) + 1
                return
            except TraceFormatError as exc:
                self.problems.append(str(exc))
                return
            bucket = self.reports.setdefault(source, [])
            report.index = len(bucket)
            bucket.append(report)
        elif mode == MODE_DELTA16:
            m1 = decode_mode1(buf, host_ns, source)
            if m1 is not None:
                self.mode1.setdefault(source, []).append(m1)


def write_bench_capture(path, header, records):
    """records: iterable of (host_ns, report bytes)."""
    meta = {"format": 1, "clock": "perf_counter_ns", "created_utc": None, "vid": None,
            "pid": None, "serial_hash": None, "board_info": None, "notes": []}
    meta.update(header or {})
    blob = json.dumps(meta, sort_keys=True).encode("utf-8")
    with gzip.open(path, "wb") as out:
        out.write(BENCH_MAGIC + struct.pack("<I", len(blob)) + blob)
        for host_ns, report in records:
            out.write(struct.pack("<QH", host_ns, len(report)) + bytes(report))


def read_bench_capture(path):
    with gzip.open(path, "rb") as stream:
        data = stream.read()
    if data[:8] != BENCH_MAGIC:
        raise TraceFormatError(f"{path}: not a MAITRC01 bench capture")
    (header_len,) = struct.unpack_from("<I", data, 8)
    header = json.loads(data[12:12 + header_len].decode("utf-8"))
    if header.get("format") != 1:
        raise UnsupportedFormatError(f"{path}: bench capture format {header.get('format')!r} "
                                     "(this tool reads 1)")
    capture = Capture(origin="bench", path=str(path), header=header)
    offset = 12 + header_len
    end = len(data)
    while offset < end:
        if offset + 10 > end:
            capture.problems.append(f"truncated record header at byte {offset}")
            break
        host_ns, length = struct.unpack_from("<QH", data, offset)
        offset += 10
        if offset + length > end:
            capture.problems.append(f"truncated record at byte {offset}")
            break
        capture.add_report(data[offset:offset + length], host_ns, 0)
        offset += length
    return capture


def load(path):
    """A bench capture file or an AquaMai export folder (or a file in one)."""
    path = Path(path)
    if path.is_dir() or path.name in ("events.bin.gz", "events.bin", "metadata.json"):
        from . import aquamai
        return aquamai.load(path if path.is_dir() else path.parent)
    return read_bench_capture(path)


# --------------------------------------------------------------------------
# Assembly


@dataclass(slots=True)
class Frame:
    frame_seq: int
    raw: tuple                 # 34 physical channels, exactly what capsense_check() read
    bits: int                  # logical touch bits after the frame
    b: dict                    # FRAME_B fields
    send_us: int               # FRAME_B, unwrapped within the boot
    host_ns: int               # FRAME_B arrival
    rx_us: int                 # unwrapped against send_us

    @property
    def epochs(self):
        return self.b["reset_epoch"], self.b["stale_epoch"], self.b["config_epoch"]

    @property
    def flags(self):
        return self.b["flags"]


@dataclass(slots=True)
class CfgSet:
    frame_seq: int
    parts: dict                # kind -> TraceReport

    @property
    def complete(self):
        return all(k in self.parts for k in CFG_KINDS)

    @property
    def sheet(self):
        return self.parts[CFG_SHEET].fields["sheet"]

    @property
    def thresholds(self):
        return self.parts[CFG_THR_A].fields["thr_lo"] + self.parts[CFG_THR_B].fields["thr_hi"]

    @property
    def consts(self):
        return dict(zip(CFG_CONST_NAMES, self.parts[CFG_CONST].fields["consts"]))

    @property
    def config_epoch(self):
        return self.parts[CFG_SHEET].fields["config_epoch"]

    @property
    def identity(self):
        report = self.parts.get(CFG_ID)
        return report.fields if report else None


@dataclass(slots=True)
class Checkpoint:
    frame_seq: int
    parts: dict                # part -> bytes(48)

    @property
    def complete(self):
        return len(self.parts) == CKPT_PARTS

    @property
    def payload(self):
        return b"".join(self.parts[k] for k in range(CKPT_PARTS))

    @property
    def epochs(self):
        p = self.payload
        return p[CKPT_EPOCHS], p[CKPT_EPOCHS + 1], p[CKPT_EPOCHS + 2]

    @property
    def bits(self):
        return int.from_bytes(self.payload[CKPT_BITS:CKPT_BITS + 5], "little")


@dataclass
class BootSegment:
    """One source, one MCU boot: frame_seq is unique within it."""
    source: int
    index: int
    boot_id16: int | None
    reports: list
    boot_id: int | None = None
    frames: dict = field(default_factory=dict)      # frame_seq -> Frame
    cfgs: dict = field(default_factory=dict)        # frame_seq -> CfgSet
    ckpts: dict = field(default_factory=dict)       # frame_seq -> Checkpoint
    publishes: list = field(default_factory=list)   # TraceReport
    statuses: list = field(default_factory=list)    # TraceReport
    orphans: dict = field(default_factory=dict)     # "FRAME_A"/"FRAME_B" -> count
    send_us: list = field(default_factory=list)     # unwrapped, parallel to reports
    sim: bool = False
    # add to send_us/rx_us for HAL ms * 1000 + TIM2->CNT (None without STATUS)
    us_base: int | None = None

    @property
    def label(self):
        boot = f"{self.boot_id:08x}" if self.boot_id is not None else (
            f"....{self.boot_id16:04x}" if self.boot_id16 is not None else "unknown")
        return f"source {self.source} boot {boot}"

    def identity(self):
        for fs in sorted(self.cfgs):
            ident = self.cfgs[fs].identity
            if ident:
                return ident
        return None

    def config_for(self, frame_seq, config_epoch):
        """The newest complete CFG set at or before frame_seq with this epoch."""
        best = None
        for fs, cfg in self.cfgs.items():
            if fs <= frame_seq and cfg.complete and cfg.config_epoch == config_epoch:
                if best is None or fs > best.frame_seq:
                    best = cfg
        return best


def _signed32(value):
    return ((value + (1 << 31)) % U32) - (1 << 31)


def _split_boots(reports):
    """Arrival-ordered reports -> list of lists, one per MCU boot. A boot ends
    where send_us runs backwards (a wrap after 71.6 min runs forwards modulo
    2^32, a reset restarts it), or where a report names another boot_id. In the
    second case the unlabelled reports after the old boot's last labelled one
    may already belong to the new boot; re-enumeration after a reset takes
    about a second, so the cut goes at the largest host-time gap."""
    boots, start = [], 0
    current_id, last_labelled = None, None
    for i, report in enumerate(reports):
        ident = boot_id16_of(report)
        if i > start:
            if _signed32(report.send_us - reports[i - 1].send_us) < 0:
                boots.append(reports[start:i])
                start, current_id, last_labelled = i, None, None
            elif ident is not None and current_id is not None and ident != current_id:
                gaps = [(reports[j].host_ns - reports[j - 1].host_ns, j)
                        for j in range(last_labelled + 1, i + 1)]
                cut = max(gaps)[1]
                boots.append(reports[start:cut])
                start, current_id, last_labelled = cut, None, None
        if ident is not None:
            if current_id is None:
                current_id = ident
            last_labelled = i
    if start < len(reports):
        boots.append(reports[start:])
    return boots


def segments(capture, source=None):
    """BootSegments of every source (or one), in arrival order."""
    out = []
    for src in sorted(capture.reports):
        if source is not None and src != source:
            continue
        for index, reports in enumerate(_split_boots(capture.reports[src])):
            out.append(_assemble(src, index, reports))
    return out


def _assemble(source, index, reports):
    seg = BootSegment(source=source, index=index, boot_id16=None, reports=reports)
    base = 0
    prev = None
    for report in reports:
        if prev is not None and report.send_us < prev:
            base += U32
        prev = report.send_us
        seg.send_us.append(base + report.send_us)
    frame_a, frame_b = {}, {}
    for report, send in zip(reports, seg.send_us):
        kind, fs = report.kind, report.frame_seq
        if kind == FRAME_A:
            frame_a[fs] = report
        elif kind == FRAME_B:
            frame_b[fs] = (report, send)
            seg.boot_id16 = report.fields["boot_id16"]
        elif kind in CFG_KINDS:
            cfg = seg.cfgs.setdefault(fs, CfgSet(fs, {}))
            cfg.parts[kind] = report
            if kind == CFG_ID:
                seg.boot_id = report.fields["boot_id"]
                if report.fields["id_flags"] & ID_FLAG_SIM:
                    seg.sim = True
        elif CKPT_BASE <= kind < CKPT_BASE + CKPT_PARTS:
            seg.ckpts.setdefault(fs, Checkpoint(fs, {}))
            seg.ckpts[fs].parts[report.fields["part"]] = report.fields["data"]
        elif kind == PUBLISH:
            seg.publishes.append(report)
        elif kind == STATUS:
            seg.statuses.append(report)
            if seg.boot_id is None:
                seg.boot_id = report.fields["boot_id"]
            if seg.us_base is None:
                # Stamps are (ms * 1000 + CNT) mod 2^32 and the unwrap above
                # starts at the capture's first report, not at boot: STATUS's
                # HAL ms says how many 2^32 us wraps came before.
                seg.us_base = round((report.fields["uptime_ms"] * 1000 - send) / U32) * U32
    if seg.boot_id16 is None and seg.boot_id is not None:
        seg.boot_id16 = seg.boot_id & 0xFFFF
    for fs, (b, send) in frame_b.items():
        a = frame_a.pop(fs, None)
        if a is None:
            seg.orphans["FRAME_B"] = seg.orphans.get("FRAME_B", 0) + 1
            continue
        raw = a.fields["raw_lo"] + b.fields["raw_hi"]
        rx = send - ((b.send_us - b.fields["rx_us"]) % U32)
        seg.frames[fs] = Frame(frame_seq=fs, raw=raw, bits=b.fields["touch_bits"], b=b.fields,
                               send_us=send, host_ns=b.host_ns, rx_us=rx)
        if b.fields["flags"] & FLAG_SIM:
            seg.sim = True
    if frame_a:
        seg.orphans["FRAME_A"] = len(frame_a)
    return seg


def kind_counts(reports):
    counts = {}
    for r in reports:
        counts[r.kind_name] = counts.get(r.kind_name, 0) + 1
    return counts


def trace_seq_gaps(reports):
    """Reports missing between consecutive arrivals (u8 trace_seq). A report
    retried after BUSY keeps its trace_seq, so a gap is real loss or an abort."""
    missing = 0
    for prev, cur in zip(reports, reports[1:]):
        missing += (cur.trace_seq - prev.trace_seq - 1) % 256
    return missing
