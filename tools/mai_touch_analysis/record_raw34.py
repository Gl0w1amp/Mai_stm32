#!/usr/bin/env python3
"""Record the mai firmware RAW_34 per-physical-channel raw capsense stream to CSV.

HID-only (no serial). Two Vendor HID collections on the same device:
  - Command : usage_page=0xFFCA usage=0x0002  ("Curva Mai Command")
  - RAW_34  : usage_page=0xFFCA usage=0x0001  ("Curva Mai Buttons" — carries the
              A5 5A raw-float stream once debug mode RAW_34 is entered)

Protocol (lifted verbatim from the Hub + firmware source so the framing matches):
  command frame : [0xFF, cmd, len, payload..., checksum]
                  checksum = wrapping u8 sum of bytes [0xFF .. last payload byte]
                  written as a 65-byte HID report: [0x00 report-id] + 64 frame bytes (zero padded)
  enter RAW_34  : cmd=0x09 (CMD_TO_DEBUG_MODE), payload=[0x01] (DEBUG_STREAM_MODE_RAW_34)
  exit debug    : cmd=0x0B (CMD_EXIT_DEBUG_MODE), payload=[]
  RAW_34 report : 24 bytes [0xA5, 0x5A, seq, part_index, value_count, u16_le * value_count ...]
                  4 parts (9,9,9,7) reassemble, in part order, into 34 channels.

Each row is one reassembled 34-channel frame: t_ms, ch00 .. ch33  (absolute raw counts).

Usage:
  python record_raw34.py --list
  python record_raw34.py --seconds 30 --out capture.csv
  python record_raw34.py --vid 0xaff1 --pid 0x52a5 --seconds 30
"""
import argparse, csv, sys, time
import hid

VENDOR_USAGE_PAGE = 0xFFCA
CMD_USAGE         = 0x0002
STREAM_USAGE      = 0x0001

CMD_TO_DEBUG_MODE   = 0x09
CMD_EXIT_DEBUG_MODE = 0x0B
DEBUG_STREAM_MODE_RAW_34 = 0x01

CMD_REPORT_SIZE = 64          # vendor HID frame size; write buffer is this + 1 (report id)
RAW34_MAGIC     = (0xA5, 0x5A)
RAW34_PARTS     = 4
SENSOR_COUNT    = 34


def _match(d, vid, pid, serial, usage):
    return (d.get("usage_page") == VENDOR_USAGE_PAGE and d.get("usage") == usage
            and (vid is None or d["vendor_id"] == vid)
            and (pid is None or d["product_id"] == pid)
            and (serial is None or d.get("serial_number") == serial))


def find_collections(vid=None, pid=None, serial=None):
    """Return (cmd_path, stream_path, info) for one device exposing both collections."""
    devs = hid.enumerate()
    cmd = [d for d in devs if _match(d, vid, pid, serial, CMD_USAGE)]
    strm = [d for d in devs if _match(d, vid, pid, serial, STREAM_USAGE)]
    if not cmd or not strm:
        return None, None, (cmd, strm)
    # pick a (vid,pid,serial) present in BOTH lists
    def key(d): return (d["vendor_id"], d["product_id"], d.get("serial_number"))
    cmd_by, strm_by = {key(d): d for d in cmd}, {key(d): d for d in strm}
    shared = [k for k in cmd_by if k in strm_by]
    if not shared:
        return None, None, (cmd, strm)
    k = shared[0]
    return cmd_by[k]["path"], strm_by[k]["path"], (cmd_by[k], strm_by[k])


def list_devices():
    devs = hid.enumerate()
    rows = [d for d in devs if d.get("usage_page") == VENDOR_USAGE_PAGE
            and d.get("usage") in (CMD_USAGE, STREAM_USAGE)]
    if not rows:
        print("No 0xFFCA command/stream collections found. Is a mai device connected?")
        return
    for d in rows:
        role = "Command(0x0002)" if d["usage"] == CMD_USAGE else "RAW34/Buttons(0x0001)"
        print(f"  vid={d['vendor_id']:#06x} pid={d['product_id']:#06x} "
              f"serial={d.get('serial_number')!r:>16}  {role:>22}  iface={d.get('interface_number')}  "
              f"prod={d.get('product_string')!r}")


def build_command(cmd, payload):
    frame = [0xFF, cmd, len(payload), *payload]
    frame.append(sum(frame) & 0xFF)                     # additive u8 checksum over [0xFF..payload]
    buf = [0x00] + frame + [0x00] * (CMD_REPORT_SIZE + 1 - 1 - len(frame))  # [report-id] + 64 bytes
    return buf


def parse_raw34(report):
    """report: list[int] of one 24-byte HID report -> (seq, part_index, [u16,...]) or None."""
    b = bytes(report)
    # unnumbered report starts at 0xA5; tolerate a stray leading report-id byte
    if len(b) >= 2 and (b[0], b[1]) != RAW34_MAGIC and len(b) >= 3 and (b[1], b[2]) == RAW34_MAGIC:
        b = b[1:]
    if len(b) < 5 or (b[0], b[1]) != RAW34_MAGIC:
        return None
    seq, part, count = b[2], b[3], b[4]
    if part >= RAW34_PARTS or count == 0 or 5 + count * 2 > len(b):
        return None
    vals = [b[5 + 2 * i] | (b[6 + 2 * i] << 8) for i in range(count)]
    return seq, part, vals


def record(stream_dev, duration_s, max_frames, writer):
    parts, cur_seq, n = [None] * RAW34_PARTS, None, 0
    t0 = time.time()
    while True:
        if duration_s and time.time() - t0 >= duration_s:
            break
        if max_frames and n >= max_frames:
            break
        rep = stream_dev.read(CMD_REPORT_SIZE, 50)      # up to 64 bytes, 50ms timeout
        if not rep:
            continue
        parsed = parse_raw34(rep)
        if not parsed:
            continue
        seq, part, vals = parsed
        if seq != cur_seq:
            cur_seq, parts = seq, [None] * RAW34_PARTS
        parts[part] = vals
        if all(p is not None for p in parts):
            channels = [v for p in parts for v in p]
            parts = [None] * RAW34_PARTS
            if len(channels) >= SENSOR_COUNT:
                writer.writerow([round((time.time() - t0) * 1000, 1), *channels[:SENSOR_COUNT]])
                n += 1
                if n % 200 == 0:
                    print(f"  ...{n} frames ({time.time()-t0:.1f}s)", file=sys.stderr)
    return n


def main():
    ap = argparse.ArgumentParser(description="Record mai RAW_34 (34 physical channels) over HID.")
    ap.add_argument("--list", action="store_true", help="list matching HID collections and exit")
    ap.add_argument("--seconds", type=float, default=20.0, help="capture duration (0 = until --max-frames / Ctrl-C)")
    ap.add_argument("--max-frames", type=int, default=0, help="stop after N reassembled frames (0 = no limit)")
    ap.add_argument("--out", default=None, help="output CSV path (default raw34_<ts>.csv)")
    ap.add_argument("--vid", type=lambda s: int(s, 0), default=None)
    ap.add_argument("--pid", type=lambda s: int(s, 0), default=None)
    ap.add_argument("--serial", default=None)
    args = ap.parse_args()

    if args.list:
        list_devices(); return 0

    cmd_path, stream_path, (cmd_c, strm_c) = find_collections(args.vid, args.pid, args.serial)
    if not cmd_path or not stream_path:
        print("Could not find BOTH the 0xFFCA/0x0002 command and 0xFFCA/0x0001 stream collections.",
              file=sys.stderr)
        print(f"  command matches: {len(cmd_c)}   stream matches: {len(strm_c)}", file=sys.stderr)
        print("  run with --list to see what is connected.", file=sys.stderr)
        return 2

    out = args.out or f"raw34_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    cmd_dev, stream_dev = hid.device(), hid.device()
    cmd_dev.open_path(cmd_path)
    stream_dev.open_path(stream_path)
    print(f"opened command + stream on the device; writing {out}", file=sys.stderr)

    n = 0
    try:
        cmd_dev.write(build_command(CMD_TO_DEBUG_MODE, [DEBUG_STREAM_MODE_RAW_34]))
        time.sleep(0.25)                                # let the firmware switch modes
        with open(out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_ms"] + [f"ch{c:02d}" for c in range(SENSOR_COUNT)])
            n = record(stream_dev, args.seconds, args.max_frames, w)
    except KeyboardInterrupt:
        print("\ninterrupted", file=sys.stderr)
    finally:
        try:
            cmd_dev.write(build_command(CMD_EXIT_DEBUG_MODE, []))
        except Exception as e:
            print(f"warning: exit-debug write failed: {e}", file=sys.stderr)
        cmd_dev.close(); stream_dev.close()

    print(f"done: {n} frames -> {out}", file=sys.stderr)
    if n == 0:
        print("NO FRAMES captured. If the Hub app is open it may own the device — close it and retry.",
              file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
