"""Readers and writers for the touch trace.

Three layers:
- the 64-byte MI_05 wire format (report id 0x31): mode 1 is the game-facing
  delta16 stream, mode 2 the trace (FRAME_A/B, the one-report FRAME_P,
  PUBLISH, CFG_*, STATUS, CHECKPOINT parts); decode_report() and the encode_*
  functions are exact inverses, so tests can build captures the way the
  firmware would. FRAME_P (kind byte bit 7) has no common header past byte 4:
  it is dispatched on the kind byte before any header check, and it decodes
  only against the previous frame record (_assemble);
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
# trace_format (byte 6 of every report but FRAME_P): 2 since FRAME_P and
# STATUS 60..63 (compact contract); this tool writes 2 and reads 1 and 2.
TRACE_FORMAT = 2
TRACE_FORMATS_READ = (1, 2)
STATUS_FORMAT2_FIELDS = ("game_path", "sync_flags", "sof_synced", "sync_position",
                         "missed_collections")

FRAME_A, FRAME_B, PUBLISH = 0x10, 0x11, 0x12
CFG_ID, CFG_SHEET, CFG_THR_A, CFG_THR_B, CFG_CONST = 0x20, 0x21, 0x22, 0x23, 0x24
STATUS = 0x28
CKPT_BASE = 0x30
CKPT_PARTS = 6
CKPT_PART_SIZE = 48
CKPT_SIZE = CKPT_PARTS * CKPT_PART_SIZE          # 288
CFG_KINDS = (CFG_ID, CFG_SHEET, CFG_THR_A, CFG_THR_B, CFG_CONST)
# FRAME_P (compact_frame_and_sof_sync.md 1): kind byte
# 0x80 | enc << 6 | shift << 3 | t33 << 1 | t32. Decoded reports carry
# kind == FRAME_P; the wire byte stays in `raw` and its parts in `fields`.
FRAME_P = 0x80
P_ABS12, P_DELTA12 = 0, 1
P_ENCODINGS = ("ABS12", "DELTA12")
P_SHIFT_MAX = 4
P_RESERVED_BIT = 0x04          # kind bit 2: not assigned by the contract
P_FIELDS_OFFSET = 13           # 34 x 12 bits in 17 groups of 3 bytes
# FRAME_B flags a FRAME_P carries over from the previous record (SIM, protocol)
P_CARRIED_FLAGS = 0x83
# A FRAME_P that matches the previous record's frame_seq low byte after a
# trace_seq gap and more than this much host time since that record may be
# 256 frames later (u8 trace_seq and u8 frame_seq both alias): not decoded.
# No FRAME_P run exceeds 600 frames/s (the trace's slot budget), so 256
# frames take at least ~0.43 s.
P_ALIAS_GUARD_NS = 250_000_000
TWO_REPORT = "two_report"      # Frame.encoding of a FRAME_A + FRAME_B record

KIND_NAMES = {FRAME_A: "FRAME_A", FRAME_B: "FRAME_B", PUBLISH: "PUBLISH",
              CFG_ID: "CFG_ID", CFG_SHEET: "CFG_SHEET", CFG_THR_A: "CFG_THR_A",
              CFG_THR_B: "CFG_THR_B", CFG_CONST: "CFG_CONST", STATUS: "STATUS",
              FRAME_P: "FRAME_P",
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
# STATUS byte 61 bits 1-2: where the SOF-synced UsbTx pass sits, µs after SOF
SYNC_POSITION_US = (800, 133, 467)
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
    """One mode-2 report. `fields` holds the kind-specific values. A FRAME_P
    has no trace_format, frame_seq or send_us on the wire: those are None
    (its frame_seq low byte is fields["frame_seq_lo"]; the whole value comes
    from the frame record it chains to)."""
    kind: int
    trace_seq: int
    trace_format: int | None
    frame_seq: int | None
    send_us: int | None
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
                "publish_marker_drop": b[58], "link_flags": b[59],
                # trace_format 2 only (decode_report drops them for format 1)
                "game_path": b[60], "sync_flags": b[61], "sof_synced": b[61] & 1,
                "sync_position": (b[61] >> 1) & 3, "missed_collections": u16(b, 62)}
    if CKPT_BASE <= kind < CKPT_BASE + CKPT_PARTS:
        return {"part": kind - CKPT_BASE, "data": bytes(b[16:64])}
    return {}


def sext12(value):
    return value - 4096 if value >= 2048 else value


def pack12(values):
    """34 values of 12 bits -> 51 bytes: group k holds f[2k] and f[2k+1] as
    b0 = f[2k] & 0xFF, b1 = f[2k] >> 8 | (f[2k+1] & 0x0F) << 4, b2 = f[2k+1] >> 4."""
    if len(values) != 34 or any(not 0 <= v <= 0xFFF for v in values):
        raise ValueError("pack12 takes 34 values of 0..4095")
    out = bytearray()
    for k in range(17):
        lo, hi = values[2 * k], values[2 * k + 1]
        out += bytes([lo & 0xFF, (lo >> 8) | ((hi & 0x0F) << 4), hi >> 4])
    return bytes(out)


def unpack12(buf, off=P_FIELDS_OFFSET):
    out = []
    for k in range(17):
        b0, b1, b2 = buf[off + 3 * k:off + 3 * k + 3]
        out += [b0 | (b1 & 0x0F) << 8, b1 >> 4 | b2 << 4]
    return tuple(out)


def _decode_frame_p(buf):
    kind = buf[3]
    shift = (kind >> 3) & 7
    if shift > P_SHIFT_MAX:
        raise TraceFormatError(f"FRAME_P kind 0x{kind:02x}: shift {shift} (0..4 only)")
    if kind & P_RESERVED_BIT:
        raise TraceFormatError(f"FRAME_P kind 0x{kind:02x}: reserved bit 2 set")
    if buf[6] == 0:
        raise TraceFormatError("FRAME_P snapshot_seq delta 0 (1..255 only)")
    t32, t33 = kind & 1, (kind >> 1) & 1
    return {"kind_byte": kind, "enc": (kind >> 6) & 1, "encoding": P_ENCODINGS[(kind >> 6) & 1],
            "shift": shift, "frame_seq_lo": buf[5], "snapshot_delta": buf[6],
            "rx_delta": u16(buf, 7),
            "touch_bits": u32(buf, 9) | t32 << 32 | t33 << 33,
            "f": unpack12(buf)}


def decode_report(buf, host_ns=0, source=0):
    """A mode-2 report, or None for anything else (mode 1 included). Raises
    TraceFormatError for a mode-2 report that breaks the fixed header and
    UnsupportedFormatError for another trace_format (byte 6). The kind byte
    is read first: a FRAME_P has none of the header bytes 5..15."""
    if report_mode(buf) != MODE_TRACE:
        return None
    if len(buf) < REPORT_SIZE:
        raise TraceFormatError(f"mode-2 report of {len(buf)} bytes")
    if buf[3] & FRAME_P:
        if buf[1] != FAMILY_VERSION:
            raise TraceFormatError(f"FRAME_P header {bytes(buf[:8]).hex()} breaks the byte 1 rule")
        return TraceReport(kind=FRAME_P, trace_seq=buf[4], trace_format=None, frame_seq=None,
                           send_us=None, fields=_decode_frame_p(buf), raw=bytes(buf[:REPORT_SIZE]),
                           host_ns=host_ns, source=source)
    if buf[1] != FAMILY_VERSION or buf[5] != 0 or buf[7] != 0:
        raise TraceFormatError(f"mode-2 report header {bytes(buf[:8]).hex()} breaks the byte 1/5/7 rules")
    if buf[6] not in TRACE_FORMATS_READ:
        raise UnsupportedFormatError(f"trace_format {buf[6]} (this tool reads 1 and 2)")
    kind = buf[3]
    fields = _decode_fields(kind, buf)
    if kind == STATUS and buf[6] == 1:
        # Format 1 firmware leaves 60..63 zero: unknown, not "all clear".
        for name in STATUS_FORMAT2_FIELDS:
            fields.pop(name, None)
    return TraceReport(kind=kind, trace_seq=buf[4], trace_format=buf[6], frame_seq=u32(buf, 8),
                       send_us=u32(buf, 12), fields=fields,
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
                ring_high_water=0, sync_state=0, publish_marker_drop=0, link_flags=0,
                game_path=0, sof_synced=0, sync_position=0, missed_collections=0):
    return struct.pack("<II9HII10BBBH", uptime_ms % U32, isr_frame_counter % U32,
                       *(v & 0xFFFF for v in (ring_drop_total, trace_abort_total,
                                              mode1_deferred_total, mode1_stale_after_trace,
                                              ckpt_skipped_total, frames_suppressed_total,
                                              mi05_stale_drop, mi05_touch_abort,
                                              mi05_dropped_frames)),
                       boot_id % U32, last_touch_seq % U32,
                       *(v & 0xFF for v in (reset_epoch, stale_epoch, pub_epoch, config_epoch,
                                            lease_epoch, ckpt_period, ring_high_water,
                                            sync_state, publish_marker_drop, link_flags)),
                       game_path & 0xFF, (sof_synced & 1) | (sync_position & 3) << 1,
                       missed_collections & 0xFFFF)


def body_ckpt_part(payload, part):
    return bytes(payload[CKPT_PART_SIZE * part:CKPT_PART_SIZE * (part + 1)])


# FRAME_P reference encoder (compact_frame_and_sof_sync.md 1.1). A "record"
# is a dict in FRAME_B field names plus frame_seq and raw (34 physical
# values): what the firmware's frame record holds.
RECORD_KEYS = ("frame_seq", "raw", "rx_us", "touch_bits", "snapshot_seq", "isr_frames",
               "reset_epoch", "stale_epoch", "config_epoch", "pub_epoch", "lease_epoch", "flags")
P_SAME_KEYS = ("reset_epoch", "stale_epoch", "config_epoch", "pub_epoch", "lease_epoch")


def _ctz_shift(mask):
    """min(4, trailing zero bits of mask); 4 when mask is 0."""
    if mask == 0:
        return P_SHIFT_MAX
    return min(P_SHIFT_MAX, (mask & -mask).bit_length() - 1)


def frame_p_encoding(raw, prev_raw):
    """(enc, shift, f[34]) of the first encoding that fits, or None: ABS12
    with shift = min(4, ctz(OR raw)) when every raw >> shift <= 4095, else
    DELTA12 with shift = min(4, ctz(OR raw | OR prev_raw)) when every
    (raw - prev_raw) / 2^shift is in -2048..2047. Both are lossless: the
    shift only drops bits that are zero in every value it applies to."""
    if len(raw) != 34:
        raise ValueError("a frame has 34 raw values")
    combined = 0
    for v in raw:
        combined |= v
    shift = _ctz_shift(combined)
    if all(v >> shift <= 0xFFF for v in raw):
        return P_ABS12, shift, tuple(v >> shift for v in raw)
    if prev_raw is None:
        return None
    for v in prev_raw:
        combined |= v
    shift = _ctz_shift(combined)
    deltas = tuple((v - p) >> shift for v, p in zip(raw, prev_raw))     # exact: both are multiples
    if all(-2048 <= d <= 2047 for d in deltas):
        return P_DELTA12, shift, tuple(d & 0xFFF for d in deltas)
    return None


def frame_p_for(record, prev):
    """The FRAME_P the firmware writes for `record` after `prev`, as a dict
    (enc, shift, f, snapshot_delta, rx_delta), or None when section 1.1 says
    FRAME_A + FRAME_B. Checks everything but the producer's own state: prev
    must be the previous frame's record, recorded in this lease (pass None
    otherwise). record["flags"] are the flags its FRAME_B would carry, so a
    sync point, a CFG or checkpoint frame and a loss resumption are not
    plain."""
    if prev is None or record["frame_seq"] != prev["frame_seq"] + 1:
        return None
    if record["flags"] & ~P_CARRIED_FLAGS:
        return None
    if (record["flags"] & P_CARRIED_FLAGS) != (prev["flags"] & P_CARRIED_FLAGS):
        return None
    if any((record[k] - prev[k]) & 0xFF for k in P_SAME_KEYS):
        return None
    if (record["isr_frames"] - prev["isr_frames"]) & 0xFFFF != 1:
        return None
    snapshot_delta = (record["snapshot_seq"] - prev["snapshot_seq"]) % U32
    rx_delta = (record["rx_us"] - prev["rx_us"]) % U32
    if not 1 <= snapshot_delta <= 255 or rx_delta > 0xFFFF:
        return None
    choice = frame_p_encoding(record["raw"], prev["raw"])
    if choice is None:
        return None
    enc, shift, values = choice
    return {"enc": enc, "shift": shift, "f": values, "snapshot_delta": snapshot_delta,
            "rx_delta": rx_delta}


def encode_frame_p(trace_seq, frame_seq, touch_bits, enc, shift, f, snapshot_delta, rx_delta):
    """A FRAME_P report (64 bytes); the arguments after touch_bits are
    frame_p_for()'s dict."""
    if not 0 <= shift <= P_SHIFT_MAX or enc not in (P_ABS12, P_DELTA12):
        raise ValueError(f"FRAME_P enc {enc} shift {shift}")
    if not 1 <= snapshot_delta <= 255 or not 0 <= rx_delta <= 0xFFFF:
        raise ValueError(f"FRAME_P deltas {snapshot_delta}/{rx_delta} out of range")
    kind = FRAME_P | enc << 6 | shift << 3 | ((touch_bits >> 33) & 1) << 1 | ((touch_bits >> 32) & 1)
    head = bytes([REPORT_ID, FAMILY_VERSION, MODE_TRACE, kind, trace_seq & 0xFF, frame_seq & 0xFF,
                  snapshot_delta])
    return head + struct.pack("<HI", rx_delta, touch_bits & 0xFFFFFFFF) + pack12(f)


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
    """One recorded frame, from FRAME_A + FRAME_B or from a FRAME_P chained to
    the record before it. `b` has the FRAME_B fields either way; for FRAME_P
    publish_delay_us and send_fn are None (not on the wire) and game_path is
    the latest FRAME_B/STATUS value before it (None when a trace_seq gap may
    have hidden a change)."""
    frame_seq: int
    raw: tuple                 # 34 physical channels, exactly what capsense_check() read
    bits: int                  # logical touch bits after the frame
    b: dict                    # FRAME_B fields
    send_us: int | None        # FRAME_B, unwrapped within the boot; None for FRAME_P
    host_ns: int               # FRAME_B / FRAME_P arrival
    rx_us: int                 # unwrapped against send_us (FRAME_P: previous record's + delta)
    encoding: str = TWO_REPORT     # or "ABS12" / "DELTA12" (FRAME_P)

    @property
    def epochs(self):
        return self.b["reset_epoch"], self.b["stale_epoch"], self.b["config_epoch"]

    @property
    def flags(self):
        return self.b["flags"]

    def record(self):
        """The frame record as frame_p_for() takes it (wire rx_us, u32)."""
        return {"frame_seq": self.frame_seq, "raw": self.raw, "touch_bits": self.bits,
                **{k: self.b[k] for k in RECORD_KEYS if k not in ("frame_seq", "raw", "touch_bits")}}


def decode_frame_p(report, prev, game_path=None):
    """The Frame a FRAME_P report reconstructs from `prev`, the previous frame
    record (a Frame), per the compact contract 1.2. The caller has checked
    that prev is complete and that its frame_seq + 1 has the report's low
    byte."""
    p = report.fields
    if p["enc"] == P_ABS12:
        raw = tuple(v << p["shift"] for v in p["f"])
    else:
        raw = tuple((old + (sext12(v) << p["shift"])) & 0xFFFF for old, v in zip(prev.raw, p["f"]))
    pb = prev.b
    b = {"raw_hi": raw[24:34], "rx_us": (pb["rx_us"] + p["rx_delta"]) % U32,
         "touch_bits": p["touch_bits"], "publish_delay_us": None,
         "reset_epoch": pb["reset_epoch"], "stale_epoch": pb["stale_epoch"],
         "config_epoch": pb["config_epoch"], "flags": pb["flags"] & P_CARRIED_FLAGS,
         "isr_frames": (pb["isr_frames"] + 1) & 0xFFFF,
         "snapshot_seq": (pb["snapshot_seq"] + p["snapshot_delta"]) % U32,
         "game_path": game_path, "lease_epoch": pb["lease_epoch"], "boot_id16": pb["boot_id16"],
         "pub_epoch": pb["pub_epoch"], "send_fn": None}
    return Frame(frame_seq=prev.frame_seq + 1, raw=raw, bits=p["touch_bits"], b=b, send_us=None,
                 host_ns=report.host_ns, rx_us=prev.rx_us + p["rx_delta"], encoding=p["encoding"])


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
    # FRAME_P reports that could not be decoded, by reason: "chain" (the
    # previous frame record is missing or incomplete) or "alias_guard"
    # (P_ALIAS_GUARD_NS)
    p_undecodable: dict = field(default_factory=dict)
    # unwrapped, parallel to reports; None for FRAME_P (no send_us on the wire)
    send_us: list = field(default_factory=list)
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
    about a second, so the cut goes at the largest host-time gap. FRAME_P
    carries no send_us: the comparison skips it."""
    boots, start = [], 0
    current_id, last_labelled = None, None
    last_send = None
    for i, report in enumerate(reports):
        ident = boot_id16_of(report)
        if i > start:
            if (report.send_us is not None and last_send is not None
                    and _signed32(report.send_us - last_send) < 0):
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
        if report.send_us is not None:
            last_send = report.send_us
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


def _two_report_frame(a, b, send):
    raw = a.fields["raw_lo"] + b.fields["raw_hi"]
    rx = send - ((b.send_us - b.fields["rx_us"]) % U32)
    return Frame(frame_seq=b.frame_seq, raw=raw, bits=b.fields["touch_bits"], b=b.fields,
                 send_us=send, host_ns=b.host_ns, rx_us=rx)


def _assemble(source, index, reports):
    """Pairs FRAME_A/B, decodes FRAME_P, groups CFG sets and checkpoints.

    Arrival (= trace_seq) order matters for FRAME_P: it decodes only against
    the frame record right before it (compact contract 1.2), and its
    game_path is the latest FRAME_B byte 57 or STATUS byte 60 before it. A
    FRAME_P that does not chain (the previous record lost, incomplete or
    itself undecodable) is counted in seg.p_undecodable, and so is every
    FRAME_P after it until the next complete FRAME_A + FRAME_B."""
    seg = BootSegment(source=source, index=index, boot_id16=None, reports=reports)
    base = 0
    prev = None
    for report in reports:
        if report.send_us is None:
            seg.send_us.append(None)
            continue
        if prev is not None and report.send_us < prev:
            base += U32
        prev = report.send_us
        seg.send_us.append(base + report.send_us)
    frame_a, late_b = {}, {}
    chain = None               # the last complete frame record (Frame)
    chain_host = None          # arrival of the report that completed it
    gap_since_chain = False    # a trace_seq gap came after it
    game_path = None           # latest FRAME_B 57 / STATUS 60; None when unknown
    last_seq = None
    for report, send in zip(reports, seg.send_us):
        kind, fs = report.kind, report.frame_seq
        if last_seq is not None and (report.trace_seq - last_seq - 1) % 256:
            # The lost report may have been a STATUS naming a new game_path.
            gap_since_chain, game_path = True, None
        last_seq = report.trace_seq
        if kind == FRAME_P:
            p = report.fields
            why = None
            if chain is None or (chain.frame_seq + 1) & 0xFF != p["frame_seq_lo"]:
                why = "chain"
            elif gap_since_chain and report.host_ns - chain_host > P_ALIAS_GUARD_NS:
                why = "alias_guard"
            if why:
                seg.p_undecodable[why] = seg.p_undecodable.get(why, 0) + 1
                chain = None
                continue
            frame = decode_frame_p(report, chain, game_path)
            seg.frames[frame.frame_seq] = frame
            chain, chain_host, gap_since_chain = frame, report.host_ns, False
        elif kind == FRAME_A:
            frame_a[fs] = report
            if fs in late_b:
                # FRAME_B before its FRAME_A (not in firmware order): pair it,
                # but it completes no chain
                b, b_send = late_b.pop(fs)
                seg.frames[fs] = _two_report_frame(frame_a.pop(fs), b, b_send)
        elif kind == FRAME_B:
            seg.boot_id16 = report.fields["boot_id16"]
            game_path = report.fields["game_path"]
            if report.fields["flags"] & FLAG_SIM:
                seg.sim = True
            a = frame_a.pop(fs, None)
            if a is None:
                late_b[fs] = (report, send)
                chain = None
                continue
            frame = _two_report_frame(a, report, send)
            seg.frames[fs] = frame
            chain, chain_host, gap_since_chain = frame, report.host_ns, False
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
            # A format-1 STATUS carries no game path: the FRAME_B's stands.
            game_path = report.fields.get("game_path", game_path)
            if seg.boot_id is None:
                seg.boot_id = report.fields["boot_id"]
            if seg.us_base is None:
                # Stamps are (ms * 1000 + CNT) mod 2^32 and the unwrap above
                # starts at the capture's first report, not at boot: STATUS's
                # HAL ms says how many 2^32 us wraps came before.
                seg.us_base = round((report.fields["uptime_ms"] * 1000 - send) / U32) * U32
    if seg.boot_id16 is None and seg.boot_id is not None:
        seg.boot_id16 = seg.boot_id & 0xFFFF
    if late_b:
        seg.orphans["FRAME_B"] = len(late_b)
    if frame_a:
        seg.orphans["FRAME_A"] = len(frame_a)
    return seg


def kind_counts(reports):
    counts = {}
    for r in reports:
        counts[r.kind_name] = counts.get(r.kind_name, 0) + 1
    return counts


def frame_encodings(seg):
    """How the segment's frame records came: two_report (FRAME_A + FRAME_B),
    ABS12 / DELTA12 (decoded FRAME_P), and FRAME_P reports not decoded."""
    counts = {TWO_REPORT: 0, "ABS12": 0, "DELTA12": 0}
    for frame in seg.frames.values():
        counts[frame.encoding] += 1
    counts["P_undecodable"] = sum(seg.p_undecodable.values())
    return counts


def trace_seq_gaps(reports):
    """Reports missing between consecutive arrivals (u8 trace_seq). A report
    retried after BUSY keeps its trace_seq, so a gap is real loss or an abort."""
    missing = 0
    for prev, cur in zip(reports, reports[1:]):
        missing += (cur.trace_seq - prev.trace_seq - 1) % 256
    return missing
