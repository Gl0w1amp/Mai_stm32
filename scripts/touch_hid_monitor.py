#!/usr/bin/env python3
"""Monitor the Curva Mai touch-strength HID stream on Windows.

--trace FILE holds a touch-trace lease (command 0x2D on the vendor HID
collection) and records every MI_05 report, mode 1 and the mode-2 trace, to a
bench capture file (docs/touch-trace.md, "Bench capture"). It is the
play-compatible replacement for RAW_34 captures: MI_01, CDC and the mode-1
touch stream keep going unchanged while it runs.
"""

from __future__ import annotations

import argparse
import collections
import ctypes
import datetime
import gzip
import hashlib
import json
import os
import shutil
import struct
import sys
import threading
import time
from ctypes import wintypes


VID_DEFAULT = 0xAFF1
PID_DEFAULT = 0x52A5
TOUCH_USAGE_PAGE = 0xFF00
TOUCH_USAGE = 0x31
VENDOR_USAGE_PAGE = 0xFFCA
VENDOR_USAGE = 0x0002
REPORT_ID = 0x31
MODE_DELTA16 = 1
MODE_TRACE = 2
SERIAL_CMD_GET_CAPSENSE_UART_STATS = 0x18
SERIAL_CMD_GET_TOUCH_HID_STATS = 0x29
SERIAL_CMD_TOUCH_TRACE = 0x2D
TRACE_OP_STOP = 0
TRACE_OP_REFRESH = 1
TRACE_OP_RESYNC = 2
TRACE_REFRESH_S = 1.0          # the lease lapses 3 s after the last refresh
CAPTURE_MAGIC = b"MAITRC01"
TRACE_KIND_NAMES = {
    0x10: "FRAME_A", 0x11: "FRAME_B", 0x12: "PUBLISH", 0x20: "CFG_ID", 0x21: "CFG_SHEET",
    0x22: "CFG_THR_A", 0x23: "CFG_THR_B", 0x24: "CFG_CONST", 0x28: "STATUS",
    0x30: "CKPT0", 0x31: "CKPT1", 0x32: "CKPT2", 0x33: "CKPT3", 0x34: "CKPT4", 0x35: "CKPT5",
}
# One-report frame: kind byte 0x80 | enc << 6 | shift << 3 | t33 << 1 | t32.
# Its bytes 5..15 are not the common header: byte 5 is frame_seq & 0xFF.
TRACE_FRAME_P = 0x80
TRACE_FRAME_P_DELTA = 0x40


def make_serial_frame(command: int, payload: bytes = b"") -> bytes:
    frame = bytearray([0xFF, command & 0xFF, len(payload) & 0xFF])
    frame.extend(payload)
    frame.append(sum(frame) & 0xFF)
    return bytes(frame)


def make_trace_lease_report(op: int, checkpoint_period: int) -> bytes:
    """65-byte vendor HID output report (report ID 0, no ID in the data):
    FF 2D 02 op period checksum, zero padded. The firmware never replies."""
    frame = make_serial_frame(SERIAL_CMD_TOUCH_TRACE, bytes([op & 0xFF, checkpoint_period & 0xFF]))
    return (b"\x00" + frame).ljust(65, b"\x00")


class CaptureWriter:
    """Bench capture file: gzip of magic, u32 header length, JSON header, then
    per report u64 host_time_ns (perf_counter_ns after the read returned),
    u16 length and the report bytes (report ID first). The header carries the
    notes of the whole capture, so records go to a side file first and the
    gzip is assembled on close."""

    def __init__(self, path: str, header: dict) -> None:
        self.path = path
        self.header = dict(header)
        self.notes: list[str] = []
        self.part_path = path + ".part"
        self.part = open(self.part_path, "wb")
        self.count = 0

    def note(self, text: str) -> None:
        self.notes.append(text)

    def record(self, host_time_ns: int, report: bytes) -> None:
        self.part.write(struct.pack("<QH", host_time_ns, len(report)))
        self.part.write(report)
        self.count += 1

    def close(self) -> None:
        self.part.close()
        header = dict(self.header, notes=self.notes)
        blob = json.dumps(header, sort_keys=True).encode("utf-8")
        with gzip.open(self.path, "wb") as out, open(self.part_path, "rb") as part:
            out.write(CAPTURE_MAGIC)
            out.write(struct.pack("<I", len(blob)))
            out.write(blob)
            shutil.copyfileobj(part, out, 1 << 16)
        os.remove(self.part_path)


def read_capture(path: str):
    """(header dict, [(host_time_ns, report bytes)]) of a bench capture file."""
    with gzip.open(path, "rb") as f:
        data = f.read()
    if data[:8] != CAPTURE_MAGIC:
        raise ValueError(f"{path}: not a bench capture file")
    (header_len,) = struct.unpack_from("<I", data, 8)
    header = json.loads(data[12:12 + header_len].decode("utf-8"))
    records = []
    offset = 12 + header_len
    while offset + 10 <= len(data):
        host_ns, length = struct.unpack_from("<QH", data, offset)
        offset += 10
        records.append((host_ns, data[offset:offset + length]))
        offset += length
    return header, records


class TraceSummary:
    """Per-interval counts of what arrived, and the gaps that matter: trace_seq
    (a report lost on the way), frame_seq between frame records and the boot
    and lease identity from STATUS.

    A FRAME_P (kind bit 7) carries only frame_seq & 0xFF: its frame_seq is
    the previous frame record's + 1 when the low byte says so, else the next
    value with that low byte (a record was lost on the way). It decodes only
    when the previous record was complete (FRAME_A + FRAME_B, or a FRAME_P
    that decoded); p_undecodable counts those that did not, until the next
    FRAME_A + FRAME_B. records counts frame records per encoding: two_report,
    ABS12, DELTA12."""

    def __init__(self) -> None:
        self.kinds: collections.Counter = collections.Counter()
        self.records: collections.Counter = collections.Counter()
        self.mode1 = 0
        self.trace_seq = None
        self.trace_seq_gaps = 0
        self.frame_seq = None
        self.frame_gaps = 0
        self.frame_a_seq = None
        self.chain_ok = False
        self.p_undecodable = 0
        self.cfg_frame_seq = None
        self.status = None

    def reopened(self) -> None:
        """The board was reopened (unplug, reset, re-enumeration): trace_seq
        and frame_seq may restart there (a reset board starts both again), so
        the next report is compared with nothing."""
        self.trace_seq = None
        self.frame_seq = None
        self.frame_a_seq = None
        self.chain_ok = False
        self.cfg_frame_seq = None

    def _feed_frame_p(self, report: bytes) -> None:
        encoding = "DELTA12" if report[3] & TRACE_FRAME_P_DELTA else "ABS12"
        if self.frame_seq is None:
            # nothing to chain to (reopened, or no frame record yet)
            self.p_undecodable += 1
            self.chain_ok = False
            return
        expected = self.frame_seq + 1
        step = (report[5] - expected) & 0xFF
        if step:
            # The firmware writes a FRAME_P only right after a recorded frame,
            # so a jump here is a frame record lost on the way.
            self.frame_gaps += 1
        if self.chain_ok and not step:
            self.records[encoding] += 1
        else:
            self.p_undecodable += 1
            self.chain_ok = False
        self.frame_seq = expected + step

    def feed(self, report: bytes) -> None:
        if len(report) < 16 or report[0] != REPORT_ID:
            return
        if report[2] == MODE_DELTA16:
            self.mode1 += 1
            return
        if report[2] != MODE_TRACE:
            return
        kind, seq = report[3], report[4]
        name = "FRAME_P" if kind & TRACE_FRAME_P else TRACE_KIND_NAMES.get(kind, f"0x{kind:02x}")
        self.kinds[name] += 1
        if self.trace_seq is not None and seq != (self.trace_seq + 1) & 0xFF:
            self.trace_seq_gaps += 1
        self.trace_seq = seq
        if kind & TRACE_FRAME_P:
            # dispatched before reading bytes 8..11: they are not frame_seq here
            self._feed_frame_p(report)
            return
        frame_seq = struct.unpack_from("<I", report, 8)[0]
        if 0x20 <= kind <= 0x24:
            self.cfg_frame_seq = frame_seq
        if kind == 0x10:
            self.frame_a_seq = frame_seq
        elif kind == 0x11:
            # Not a gap: RECORDS_LOST or SYNC on this frame, or a sync point
            # in between whose own frame record did not fit the ring (its CFG
            # set and checkpoint cover it, and the frame after it carries no
            # flag: docs/touch-trace.md, "Recording rules").
            explained = bool(report[50] & 0x60) or (
                self.frame_seq is not None and self.cfg_frame_seq is not None
                and self.frame_seq < self.cfg_frame_seq < frame_seq)
            if self.frame_seq is not None and frame_seq != self.frame_seq + 1 and not explained:
                self.frame_gaps += 1
            self.frame_seq = frame_seq
            self.chain_ok = self.frame_a_seq == frame_seq
            self.frame_a_seq = None
            if self.chain_ok:
                self.records["two_report"] += 1
        elif kind == 0x28 and len(report) >= 60:
            self.status = {
                "boot_id": f"{struct.unpack_from('<I', report, 42)[0]:08x}",
                "lease_epoch": report[54],
                "suppressed": struct.unpack_from("<H", report, 34)[0],
                "ring_drop": struct.unpack_from("<H", report, 24)[0],
                "mode1_deferred": struct.unpack_from("<H", report, 28)[0],
                "sync_state": report[57],
                "link": report[59],
            }
            if len(report) >= 64:
                # 0 from firmware without FRAME_P
                self.status.update({
                    "game_path": report[60],
                    "sof_synced": report[61] & 1,
                    "sync_pos": (report[61] >> 1) & 3,
                    "missed_collections": struct.unpack_from("<H", report, 62)[0],
                })

    def line(self) -> str:
        kinds = " ".join(f"{name}={n}" for name, n in sorted(self.kinds.items()))
        text = (f"mode1={self.mode1} {kinds or 'no trace reports'} "
                f"trace_seq_gaps={self.trace_seq_gaps} frame_gaps={self.frame_gaps}")
        if self.records or self.p_undecodable:
            text += (f" records two_report={self.records['two_report']} "
                     f"ABS12={self.records['ABS12']} DELTA12={self.records['DELTA12']} "
                     f"p_undecodable={self.p_undecodable}")
        if self.status:
            text += " status=" + json.dumps(self.status, sort_keys=True)
        self.kinds.clear()
        self.records.clear()
        self.mode1 = 0
        return text


def read_serial_frame(ser, wanted_command: int, timeout_s: float = 1.0) -> bytes | None:
    deadline = time.time() + timeout_s
    buf = bytearray()
    while time.time() < deadline:
        buf.extend(ser.read(128))
        while len(buf) >= 4:
            while buf and buf[0] != 0xFF:
                del buf[0]
            if len(buf) < 4:
                break
            length = buf[2] + 4
            if length < 4 or length > 128:
                del buf[0]
                continue
            if len(buf) < length:
                break
            frame = bytes(buf[:length])
            del buf[:length]
            if (sum(frame[:-1]) & 0xFF) == frame[-1] and frame[1] == wanted_command:
                return frame
        time.sleep(0.002)
    return None


def query_cdc_stats(port: str, reset: bool) -> None:
    try:
        import serial
    except ImportError:
        print("cdc: pyserial is not installed")
        return

    with serial.Serial(port, 115200, timeout=0.02, write_timeout=1) as ser:
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        payload = b"\x01" if reset else b""
        ser.write(make_serial_frame(SERIAL_CMD_GET_TOUCH_HID_STATS, payload))
        ser.flush()
        touch_stats = read_serial_frame(ser, SERIAL_CMD_GET_TOUCH_HID_STATS)
        ser.write(make_serial_frame(SERIAL_CMD_GET_CAPSENSE_UART_STATS))
        ser.flush()
        capsense_stats = read_serial_frame(ser, SERIAL_CMD_GET_CAPSENSE_UART_STATS)

    if touch_stats:
        p = touch_stats[3:-1]
        values = struct.unpack_from("<11I4B", p)
        keys = (
            "frame_start",
            "part_send_ok",
            "busy_retry",
            "not_ready_retry",
            "send_fail",
            "stale_drop",
            "last_frame_interval_ms",
            "max_frame_interval_ms",
            "last_part_latency_ms",
            "max_part_latency_ms",
            "dropped_frames",
            "pending",
            "part_index",
            "in_ready",
            "reserved",
        )
        print("touch_hid_stats:", dict(zip(keys, values)))
    else:
        print("touch_hid_stats: no response")

    if capsense_stats:
        p = capsense_stats[3:-1]
        counts = struct.unpack_from("<8I", p)
        print(
            "capsense_uart_stats:",
            {
                "checksum_accept": counts[0],
                "rolling_accept": counts[1],
                "legacy_accept": counts[2],
                "protocol_version": p[32],
                "legacy_offset": p[33],
                "failure_streak": p[34],
            },
        )
    else:
        print("capsense_uart_stats: no response")


class GUID(ctypes.Structure):
    _fields_ = [
        ("Data1", wintypes.DWORD),
        ("Data2", wintypes.WORD),
        ("Data3", wintypes.WORD),
        ("Data4", ctypes.c_ubyte * 8),
    ]


class DeviceInterfaceData(ctypes.Structure):
    _fields_ = [
        ("cbSize", wintypes.DWORD),
        ("InterfaceClassGuid", GUID),
        ("Flags", wintypes.DWORD),
        ("Reserved", ctypes.c_void_p),
    ]


class DeviceInterfaceDetailData(ctypes.Structure):
    _fields_ = [("cbSize", wintypes.DWORD), ("DevicePath", wintypes.WCHAR * 1024)]


class HidAttributes(ctypes.Structure):
    _fields_ = [
        ("Size", wintypes.ULONG),
        ("VendorID", wintypes.USHORT),
        ("ProductID", wintypes.USHORT),
        ("VersionNumber", wintypes.USHORT),
    ]


class HidCaps(ctypes.Structure):
    _fields_ = [
        ("Usage", wintypes.USHORT),
        ("UsagePage", wintypes.USHORT),
        ("InputReportByteLength", wintypes.USHORT),
        ("OutputReportByteLength", wintypes.USHORT),
        ("FeatureReportByteLength", wintypes.USHORT),
        ("Reserved", wintypes.USHORT * 17),
        ("NumberLinkCollectionNodes", wintypes.USHORT),
        ("NumberInputButtonCaps", wintypes.USHORT),
        ("NumberInputValueCaps", wintypes.USHORT),
        ("NumberInputDataIndices", wintypes.USHORT),
        ("NumberOutputButtonCaps", wintypes.USHORT),
        ("NumberOutputValueCaps", wintypes.USHORT),
        ("NumberOutputDataIndices", wintypes.USHORT),
        ("NumberFeatureButtonCaps", wintypes.USHORT),
        ("NumberFeatureValueCaps", wintypes.USHORT),
        ("NumberFeatureDataIndices", wintypes.USHORT),
    ]


class Overlapped(ctypes.Structure):
    _fields_ = [
        ("Internal", ctypes.c_void_p),
        ("InternalHigh", ctypes.c_void_p),
        ("Offset", wintypes.DWORD),
        ("OffsetHigh", wintypes.DWORD),
        ("hEvent", wintypes.HANDLE),
    ]


class HidApi:
    DIGCF_PRESENT = 0x02
    DIGCF_DEVICEINTERFACE = 0x10
    GENERIC_READ = 0x80000000
    GENERIC_WRITE = 0x40000000
    FILE_SHARE_READ = 0x01
    FILE_SHARE_WRITE = 0x02
    OPEN_EXISTING = 3
    FILE_FLAG_OVERLAPPED = 0x40000000
    ERROR_IO_PENDING = 997
    ERROR_TIMEOUT = 1460
    WAIT_OBJECT_0 = 0
    INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
    HIDP_STATUS_SUCCESS = 0x110000

    def __init__(self) -> None:
        self.hid = ctypes.WinDLL("hid", use_last_error=True)
        self.setupapi = ctypes.WinDLL("setupapi", use_last_error=True)
        self.kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        self._configure_types()

    def _configure_types(self) -> None:
        self.hid.HidD_GetHidGuid.argtypes = [ctypes.POINTER(GUID)]
        self.hid.HidD_GetAttributes.argtypes = [wintypes.HANDLE, ctypes.POINTER(HidAttributes)]
        self.hid.HidD_GetPreparsedData.argtypes = [wintypes.HANDLE, ctypes.POINTER(ctypes.c_void_p)]
        self.hid.HidD_FreePreparsedData.argtypes = [ctypes.c_void_p]
        self.hid.HidP_GetCaps.argtypes = [ctypes.c_void_p, ctypes.POINTER(HidCaps)]
        self.hid.HidP_GetCaps.restype = wintypes.LONG

        self.setupapi.SetupDiGetClassDevsW.argtypes = [
            ctypes.POINTER(GUID),
            wintypes.LPCWSTR,
            wintypes.HWND,
            wintypes.DWORD,
        ]
        self.setupapi.SetupDiGetClassDevsW.restype = ctypes.c_void_p
        self.setupapi.SetupDiEnumDeviceInterfaces.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.POINTER(GUID),
            wintypes.DWORD,
            ctypes.POINTER(DeviceInterfaceData),
        ]
        self.setupapi.SetupDiGetDeviceInterfaceDetailW.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(DeviceInterfaceData),
            ctypes.c_void_p,
            wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD),
            ctypes.c_void_p,
        ]
        self.setupapi.SetupDiDestroyDeviceInfoList.argtypes = [ctypes.c_void_p]

        self.kernel32.CreateFileW.argtypes = [
            wintypes.LPCWSTR,
            wintypes.DWORD,
            wintypes.DWORD,
            ctypes.c_void_p,
            wintypes.DWORD,
            wintypes.DWORD,
            wintypes.HANDLE,
        ]
        self.kernel32.CreateFileW.restype = wintypes.HANDLE
        self.kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
        self.kernel32.CreateEventW.argtypes = [ctypes.c_void_p, wintypes.BOOL, wintypes.BOOL, wintypes.LPCWSTR]
        self.kernel32.CreateEventW.restype = wintypes.HANDLE
        self.kernel32.ReadFile.argtypes = [
            wintypes.HANDLE,
            ctypes.c_void_p,
            wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD),
            ctypes.POINTER(Overlapped),
        ]
        self.kernel32.WaitForSingleObject.argtypes = [wintypes.HANDLE, wintypes.DWORD]
        self.kernel32.GetOverlappedResult.argtypes = [
            wintypes.HANDLE,
            ctypes.POINTER(Overlapped),
            ctypes.POINTER(wintypes.DWORD),
            wintypes.BOOL,
        ]
        self.kernel32.CancelIo.argtypes = [wintypes.HANDLE]
        self.kernel32.WriteFile.argtypes = [
            wintypes.HANDLE,
            ctypes.c_void_p,
            wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD),
            ctypes.POINTER(Overlapped),
        ]
        self.kernel32.CancelIoEx.argtypes = [wintypes.HANDLE, ctypes.POINTER(Overlapped)]
        self.hid.HidD_GetSerialNumberString.argtypes = [wintypes.HANDLE, ctypes.c_void_p, wintypes.ULONG]

    def open(self, path: str, overlapped: bool = False):
        flags = self.FILE_FLAG_OVERLAPPED if overlapped else 0
        return self.kernel32.CreateFileW(
            path,
            self.GENERIC_READ | self.GENERIC_WRITE,
            self.FILE_SHARE_READ | self.FILE_SHARE_WRITE,
            None,
            self.OPEN_EXISTING,
            flags,
            None,
        )

    def close(self, handle) -> None:
        if handle and handle != self.INVALID_HANDLE_VALUE:
            self.kernel32.CloseHandle(handle)

    def get_caps(self, handle):
        attrs = HidAttributes()
        attrs.Size = ctypes.sizeof(attrs)
        if not self.hid.HidD_GetAttributes(handle, ctypes.byref(attrs)):
            return None

        preparsed = ctypes.c_void_p()
        caps = HidCaps()
        if not self.hid.HidD_GetPreparsedData(handle, ctypes.byref(preparsed)):
            return None
        try:
            status = self.hid.HidP_GetCaps(preparsed, ctypes.byref(caps))
        finally:
            self.hid.HidD_FreePreparsedData(preparsed)
        if status != self.HIDP_STATUS_SUCCESS:
            return None
        return attrs, caps

    def enumerate_hid(self, vid: int, pid: int):
        guid = GUID()
        self.hid.HidD_GetHidGuid(ctypes.byref(guid))
        info = self.setupapi.SetupDiGetClassDevsW(
            ctypes.byref(guid), None, None, self.DIGCF_PRESENT | self.DIGCF_DEVICEINTERFACE
        )
        matches = []
        index = 0
        try:
            while True:
                iface = DeviceInterfaceData()
                iface.cbSize = ctypes.sizeof(iface)
                if not self.setupapi.SetupDiEnumDeviceInterfaces(info, None, ctypes.byref(guid), index, ctypes.byref(iface)):
                    break
                detail = DeviceInterfaceDetailData()
                detail.cbSize = 8 if ctypes.sizeof(ctypes.c_void_p) == 8 else 6
                needed = wintypes.DWORD()
                ok = self.setupapi.SetupDiGetDeviceInterfaceDetailW(
                    info, ctypes.byref(iface), ctypes.byref(detail), ctypes.sizeof(detail), ctypes.byref(needed), None
                )
                if ok:
                    path = detail.DevicePath
                    needle = f"vid_{vid:04x}&pid_{pid:04x}"
                    if needle in path.lower():
                        handle = self.open(path)
                        try:
                            caps = self.get_caps(handle) if handle and handle != self.INVALID_HANDLE_VALUE else None
                        finally:
                            self.close(handle)
                        if caps:
                            attrs, hid_caps = caps
                            matches.append((path, attrs, hid_caps))
                index += 1
        finally:
            self.setupapi.SetupDiDestroyDeviceInfoList(info)
        return matches

    def read_one(self, handle, report_len: int, timeout_ms: int):
        return self.read_report(handle, report_len, timeout_ms)[0]

    def read_report(self, handle, report_len: int, timeout_ms: int):
        """(report or None, Win32 error); error 0 with no report is a timeout."""
        buf = (ctypes.c_ubyte * report_len)()
        got = wintypes.DWORD(0)
        event = self.kernel32.CreateEventW(None, True, False, None)
        ov = Overlapped()
        ov.hEvent = event
        try:
            ok = self.kernel32.ReadFile(handle, buf, report_len, ctypes.byref(got), ctypes.byref(ov))
            if not ok:
                err = ctypes.get_last_error()
                if err != self.ERROR_IO_PENDING:
                    return None, err
                wait = self.kernel32.WaitForSingleObject(event, timeout_ms)
                if wait != self.WAIT_OBJECT_0:
                    self.kernel32.CancelIo(handle)
                    # The buffer and OVERLAPPED stay in use until the cancel
                    # lands; a report that completed first is still a report.
                    if self.kernel32.GetOverlappedResult(handle, ctypes.byref(ov), ctypes.byref(got), True):
                        return bytes(buf[: got.value]), 0
                    return None, 0
                if not self.kernel32.GetOverlappedResult(handle, ctypes.byref(ov), ctypes.byref(got), False):
                    return None, ctypes.get_last_error()
            return bytes(buf[: got.value]), 0
        finally:
            self.kernel32.CloseHandle(event)

    def write_report(self, handle, data: bytes, timeout_ms: int) -> tuple[bool, int]:
        """Overlapped write with a bound: the firmware can NAK vendor OUT for
        ~40 ms (a settings flash erase stalls the CPU). (ok, Win32 error)."""
        buf = (ctypes.c_ubyte * len(data)).from_buffer_copy(data)
        written = wintypes.DWORD(0)
        event = self.kernel32.CreateEventW(None, True, False, None)
        ov = Overlapped()
        ov.hEvent = event
        try:
            if self.kernel32.WriteFile(handle, buf, len(data), ctypes.byref(written), ctypes.byref(ov)):
                return True, 0
            err = ctypes.get_last_error()
            if err != self.ERROR_IO_PENDING:
                return False, err
            if self.kernel32.WaitForSingleObject(event, timeout_ms) != self.WAIT_OBJECT_0:
                self.kernel32.CancelIoEx(handle, ctypes.byref(ov))
                # The buffer and OVERLAPPED stay in use until the cancel lands.
                self.kernel32.GetOverlappedResult(handle, ctypes.byref(ov), ctypes.byref(written), True)
                return False, self.ERROR_TIMEOUT
            if not self.kernel32.GetOverlappedResult(handle, ctypes.byref(ov), ctypes.byref(written), False):
                return False, ctypes.get_last_error()
            return True, 0
        finally:
            self.kernel32.CloseHandle(event)

    def serial_number(self, handle) -> str | None:
        buf = ctypes.create_unicode_buffer(128)
        if not self.hid.HidD_GetSerialNumberString(handle, buf, ctypes.sizeof(buf)):
            return None
        return buf.value or None


def parse_touch_report(report: bytes) -> dict:
    values = [report[16 + i * 2] | (report[17 + i * 2] << 8) for i in range(17)]
    return {
        "report_id": report[0],
        "version": report[1],
        "mode": report[2],
        "stream_seq": report[3],
        "part": report[4],
        "part_count": report[5],
        "first_logical": report[6],
        "value_count": report[7],
        "tick_ms": struct.unpack_from("<I", report, 8)[0],
        "flags": report[12],
        "link_flags": report[13],
        "link_protocol": report[14],
        "values": values,
        "touch_bits": report[50:55],
        "dropped_frames": report[55] | (report[56] << 8),
        "snapshot_seq": struct.unpack_from("<I", report, 57)[0],
        "frame_interval_ms": report[61] | (report[62] << 8),
    }


def monitor(args: argparse.Namespace) -> int:
    api = HidApi()
    devices = api.enumerate_hid(args.vid, args.pid)
    if args.list:
        print(f"hid_collections: {len(devices)}")
        for index, (path, attrs, caps) in enumerate(devices):
            print(
                index,
                f"vid={attrs.VendorID:04x} pid={attrs.ProductID:04x} "
                f"page=0x{caps.UsagePage:04x} usage=0x{caps.Usage:04x} "
                f"in={caps.InputReportByteLength} out={caps.OutputReportByteLength}",
                path,
            )

    touch = [(path, caps) for path, _attrs, caps in devices if caps.UsagePage == TOUCH_USAGE_PAGE and caps.Usage == TOUCH_USAGE]
    if not touch:
        print("touch_hid: not found")
        return 2

    path, caps = touch[0]
    report_len = caps.InputReportByteLength
    handle = api.open(path, overlapped=True)
    if not handle or handle == api.INVALID_HANDLE_VALUE:
        print(f"touch_hid: open failed, error={ctypes.get_last_error()}")
        return 3

    packets = []
    trace_reports = 0
    deadline = time.perf_counter() + args.duration
    try:
        while time.perf_counter() < deadline:
            report = api.read_one(handle, report_len, args.timeout_ms)
            if not report:
                continue
            # Byte 2 names the layout: only mode 1 is the touch-strength
            # stream; mode 2 is a touch trace some other host leases.
            if len(report) >= 64 and report[0] == REPORT_ID and report[2] == MODE_DELTA16:
                packets.append((time.perf_counter(), report))
            elif len(report) >= 3 and report[2] == MODE_TRACE:
                trace_reports += 1
    finally:
        api.close(handle)

    parsed = [parse_touch_report(report) for _ts, report in packets]
    part0 = [row for row in parsed if row["part"] == 0]
    part1 = [row for row in parsed if row["part"] == 1]
    nonzero = [row for row in parsed if any(row["values"]) or any(row["touch_bits"])]
    intervals = [
        (packets[i][0] - packets[i - 1][0]) * 1000.0
        for i in range(1, len(packets))
        if packets[i][1][4] == 0 and packets[i - 1][1][4] == 1
    ]

    print(
        "touch_hid_capture:",
        {
            "valid_packets": len(parsed),
            "part0": len(part0),
            "part1": len(part1),
            "frame_hz": round(len(part0) / args.duration, 2) if args.duration else 0,
            "packet_hz": round(len(parsed) / args.duration, 2) if args.duration else 0,
            "nonzero_packets": len(nonzero),
            "drop_first_last": (
                parsed[0]["dropped_frames"],
                parsed[-1]["dropped_frames"],
            )
            if parsed
            else None,
            "part_boundary_interval_avg_ms": round(sum(intervals) / len(intervals), 3) if intervals else None,
            "trace_reports_skipped": trace_reports,
        },
    )

    for row in nonzero[: args.samples]:
        print(
            "sample:",
            {
                "seq": row["stream_seq"],
                "part": row["part"],
                "first_logical": row["first_logical"],
                "tick_ms": row["tick_ms"],
                "snapshot_seq": row["snapshot_seq"],
                "link_flags": row["link_flags"],
                "link_protocol": row["link_protocol"],
                "frame_interval_ms": row["frame_interval_ms"],
                "values0_8": row["values"][:9],
                "touch_bits": row["touch_bits"].hex(" "),
                "dropped_frames": row["dropped_frames"],
            },
        )

    if args.cdc:
        query_cdc_stats(args.cdc, args.reset_stats)

    return 0


class LeaseWriter(threading.Thread):
    """Holds the trace lease: op=2 (refresh + resync) after every (re)open of
    the board, op=1 every second in between. Its own thread, so a write the
    firmware stalls never stops the MI_05 reader."""

    WRITE_TIMEOUT_MS = 50

    def __init__(self, api: HidApi, period: int, capture: CaptureWriter) -> None:
        super().__init__(daemon=True)
        self.api = api
        self.period = period
        self.capture = capture
        self.lock = threading.Lock()
        self.handle = None
        self.resync = False
        self.stop_event = threading.Event()
        self.wake = threading.Event()
        self.ok = 0
        self.failed = 0

    def attach(self, handle) -> None:
        with self.lock:
            self.handle = handle
            self.resync = True
        self.wake.set()

    def detach(self) -> None:
        with self.lock:
            self.handle = None

    def send(self, op: int) -> None:
        with self.lock:
            if self.handle is None:
                return
            start = time.perf_counter()
            ok, err = self.api.write_report(self.handle, make_trace_lease_report(op, self.period),
                                            self.WRITE_TIMEOUT_MS)
            if ok:
                self.ok += 1
            else:
                self.failed += 1
                self.capture.note(f"lease op={op} failed error={err} "
                                  f"after {1000 * (time.perf_counter() - start):.1f} ms")

    def run(self) -> None:
        while not self.stop_event.is_set():
            with self.lock:
                op = TRACE_OP_RESYNC if self.resync else TRACE_OP_REFRESH
                self.resync = False
            self.send(op)
            self.wake.wait(TRACE_REFRESH_S)
            self.wake.clear()


def open_trace_collections(api: HidApi, vid: int, pid: int):
    """(MI_05 handle, its input report length, vendor handle), or None."""
    devices = api.enumerate_hid(vid, pid)
    touch = [(path, caps) for path, _attrs, caps in devices
             if caps.UsagePage == TOUCH_USAGE_PAGE and caps.Usage == TOUCH_USAGE]
    vendor = [path for path, _attrs, caps in devices
              if caps.UsagePage == VENDOR_USAGE_PAGE and caps.Usage == VENDOR_USAGE]
    if not touch or not vendor:
        return None
    touch_handle = api.open(touch[0][0], overlapped=True)
    vendor_handle = api.open(vendor[0], overlapped=True)
    if (not touch_handle or touch_handle == api.INVALID_HANDLE_VALUE or
            not vendor_handle or vendor_handle == api.INVALID_HANDLE_VALUE):
        api.close(touch_handle)
        api.close(vendor_handle)
        return None
    return touch_handle, touch[0][1].InputReportByteLength, vendor_handle


def trace_capture(args: argparse.Namespace) -> int:
    api = HidApi()
    conn = open_trace_collections(api, args.vid, args.pid)
    if conn is None:
        print("trace: touch or vendor HID collection not found, or open failed")
        return 2

    serial = api.serial_number(conn[0])
    created = datetime.datetime.now(datetime.timezone.utc).replace(second=0, microsecond=0)
    capture = CaptureWriter(args.trace, {
        "format": 1,
        "clock": "perf_counter_ns",
        "created_utc": created.strftime("%Y-%m-%dT%H:%MZ"),
        "vid": args.vid,
        "pid": args.pid,
        # Tells the boards of one bench apart without naming them.
        "serial_hash": hashlib.sha256(serial.encode("utf-8")).hexdigest()[:16] if serial else None,
        "board_info": None,
    })
    lease = LeaseWriter(api, args.trace_period, capture)
    summary = TraceSummary()
    capture.note(f"lease: op=2 then op=1 every {TRACE_REFRESH_S:g} s, "
                 f"checkpoint period {args.trace_period}")
    lease.attach(conn[2])
    lease.start()
    deadline = time.perf_counter() + args.duration
    next_line = time.perf_counter() + 1.0
    next_open = 0.0
    try:
        while time.perf_counter() < deadline:
            now = time.perf_counter()
            if now >= next_line:
                next_line += 1.0
                print("trace:", summary.line() if conn else "board gone, reopening", flush=True)
            if conn is None:
                # Unplugged, reset or re-enumerated: reopen, and resync the
                # lease (a reset board has a new boot_id and no lease).
                if now >= next_open:
                    conn = open_trace_collections(api, args.vid, args.pid)
                    next_open = now + 1.0
                    if conn is not None:
                        capture.note(f"reopened at {time.perf_counter_ns()} ns")
                        summary.reopened()
                        lease.attach(conn[2])
                        continue
                time.sleep(0.05)
                continue
            report, err = api.read_report(conn[0], conn[1], args.timeout_ms)
            if report:
                capture.record(time.perf_counter_ns(), report)
                summary.feed(report)
            elif err:
                capture.note(f"read error {err} at {time.perf_counter_ns()} ns, reopening")
                lease.detach()
                api.close(conn[0])
                api.close(conn[2])
                conn = None
    except KeyboardInterrupt:
        capture.note("stopped by Ctrl+C")
    finally:
        lease.stop_event.set()
        lease.wake.set()
        lease.join(timeout=2.0)
        if conn is not None:
            # Ends the lease for every holder until its next refresh (<= 1 s).
            lease.send(TRACE_OP_STOP)
            capture.note("op=0 sent on exit")
            lease.detach()
            api.close(conn[0])
            api.close(conn[2])
        capture.note(f"lease writes ok={lease.ok} failed={lease.failed}")
        capture.close()
    print(f"trace: {capture.count} reports written to {args.trace}")
    return 0


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vid", type=lambda value: int(value, 0), default=VID_DEFAULT)
    parser.add_argument("--pid", type=lambda value: int(value, 0), default=PID_DEFAULT)
    parser.add_argument("--duration", type=float, default=3.0)
    parser.add_argument("--timeout-ms", type=int, default=300)
    parser.add_argument("--samples", type=int, default=4)
    parser.add_argument("--list", action="store_true")
    parser.add_argument("--cdc", help="Optional CDC COM port, for example COM8")
    parser.add_argument("--reset-stats", action="store_true")
    parser.add_argument("--trace", metavar="FILE",
                        help="hold a touch-trace lease and record every MI_05 report to FILE "
                             "(bench capture, .mtrc.gz) for --duration seconds or until Ctrl+C")
    parser.add_argument("--trace-period", type=int, default=64,
                        help="checkpoint every N recorded frames (0 = sync points only, minimum 16)")
    args = parser.parse_args(argv)
    if args.trace:
        return trace_capture(args)
    return monitor(args)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
