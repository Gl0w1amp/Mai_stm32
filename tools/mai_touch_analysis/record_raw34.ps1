<#
  record_raw34.ps1 - record the mai firmware RAW_34 per-physical-channel raw stream to CSV.
  Pure PowerShell + Win32/HID P/Invoke. No Python, no drivers, no admin. Windows only.

  Double-click record_raw34.bat, or:
    powershell -ExecutionPolicy Bypass -File record_raw34.ps1 -Seconds 30
    powershell -ExecutionPolicy Bypass -File record_raw34.ps1 -List

  HID-only transport (matches the Hub source byte-for-byte):
    command  : Vendor HID usage 0xFFCA/0x0002 ; frame [0xFF,cmd,len,payload..,checksum]
               checksum = sum([0xFF..payload]) mod 256 ; written as [0x00]+OutputReport bytes
    enter    : cmd 0x09 payload [0x01] (RAW_34) ; exit cmd 0x0B
    RAW_34   : HID usage 0xFFCA/0x0001, 24-byte reports [0xA5,0x5A,seq,part,count,u16le*count],
               4 parts -> 34 channels.

  Output CSV: t_ms, ch00 .. ch33  (absolute raw counts), written next to this script.
#>
param(
  [double]$Seconds = 60,
  [int]$MaxFrames = 0,
  [string]$Out = "",
  [string]$DeviceVid = "",
  [string]$DevicePid = "",
  [switch]$List
)
$ErrorActionPreference = "Stop"

if (-not ([System.Management.Automation.PSTypeName]'MaiRaw34').Type) {
Add-Type -TypeDefinition @'
using System;
using System.IO;
using System.Text;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Runtime.InteropServices;

public static class MaiRaw34
{
    [DllImport("hid.dll")] static extern void HidD_GetHidGuid(out Guid g);
    [DllImport("hid.dll")] static extern bool HidD_GetAttributes(IntPtr h, ref HIDD_ATTRIBUTES a);
    [DllImport("hid.dll")] static extern bool HidD_GetPreparsedData(IntPtr h, out IntPtr pp);
    [DllImport("hid.dll")] static extern bool HidD_FreePreparsedData(IntPtr pp);
    [DllImport("hid.dll")] static extern int  HidP_GetCaps(IntPtr pp, ref HIDP_CAPS caps);
    [DllImport("setupapi.dll", SetLastError=true)] static extern IntPtr SetupDiGetClassDevs(ref Guid g, IntPtr e, IntPtr w, uint f);
    [DllImport("setupapi.dll", SetLastError=true)] static extern bool SetupDiEnumDeviceInterfaces(IntPtr s, IntPtr d, ref Guid g, uint i, ref SP_DEVICE_INTERFACE_DATA a);
    [DllImport("setupapi.dll", SetLastError=true, CharSet=CharSet.Unicode)] static extern bool SetupDiGetDeviceInterfaceDetail(IntPtr s, ref SP_DEVICE_INTERFACE_DATA a, IntPtr det, int detSize, ref int req, IntPtr di);
    [DllImport("setupapi.dll")] static extern bool SetupDiDestroyDeviceInfoList(IntPtr s);
    [DllImport("kernel32.dll", SetLastError=true, CharSet=CharSet.Unicode)] static extern IntPtr CreateFile(string n, uint acc, uint share, IntPtr sec, uint disp, uint flags, IntPtr tmpl);
    [DllImport("kernel32.dll", SetLastError=true)] static extern bool ReadFile(IntPtr h, IntPtr buf, uint toRead, out uint read, IntPtr ov);
    [DllImport("kernel32.dll", SetLastError=true)] static extern bool WriteFile(IntPtr h, byte[] buf, uint toWrite, out uint written, IntPtr ov);
    [DllImport("kernel32.dll", SetLastError=true)] static extern bool CloseHandle(IntPtr h);

    [StructLayout(LayoutKind.Sequential)] struct SP_DEVICE_INTERFACE_DATA { public int cbSize; public Guid g; public int Flags; public IntPtr Reserved; }
    [StructLayout(LayoutKind.Sequential)] struct HIDD_ATTRIBUTES { public int Size; public ushort Vid; public ushort Pid; public ushort Ver; }
    [StructLayout(LayoutKind.Sequential)] struct HIDP_CAPS {
        public ushort Usage, UsagePage, InLen, OutLen, FeatLen;
        [MarshalAs(UnmanagedType.ByValArray, SizeConst=27)] public ushort[] Reserved;
    }

    const uint DIGCF = 0x12;                       // PRESENT | DEVICEINTERFACE
    const uint GENERIC_READ = 0x80000000, GENERIC_WRITE = 0x40000000;
    const uint SHARE_RW = 0x3, OPEN_EXISTING = 3;
    const int  HIDP_STATUS_SUCCESS = 0x00110000;
    static readonly IntPtr INVALID = new IntPtr(-1);

    public class Dev { public string Path; public ushort Vid, Pid, UsagePage, Usage, InLen, OutLen; }

    public static List<Dev> Enumerate() {
        var list = new List<Dev>();
        Guid g; HidD_GetHidGuid(out g);
        IntPtr s = SetupDiGetClassDevs(ref g, IntPtr.Zero, IntPtr.Zero, DIGCF);
        if (s == INVALID) return list;
        try {
            var did = new SP_DEVICE_INTERFACE_DATA();
            did.cbSize = Marshal.SizeOf(typeof(SP_DEVICE_INTERFACE_DATA));
            for (uint i = 0; SetupDiEnumDeviceInterfaces(s, IntPtr.Zero, ref g, i, ref did); i++) {
                int req = 0;
                SetupDiGetDeviceInterfaceDetail(s, ref did, IntPtr.Zero, 0, ref req, IntPtr.Zero);
                if (req <= 0) continue;
                IntPtr det = Marshal.AllocHGlobal(req);
                try {
                    Marshal.WriteInt32(det, 0, IntPtr.Size == 8 ? 8 : 6);
                    int req2 = 0;
                    if (!SetupDiGetDeviceInterfaceDetail(s, ref did, det, req, ref req2, IntPtr.Zero)) continue;
                    string path = Marshal.PtrToStringUni(new IntPtr(det.ToInt64() + 4));
                    var d = Query(path);
                    if (d != null) list.Add(d);
                } finally { Marshal.FreeHGlobal(det); }
            }
        } finally { SetupDiDestroyDeviceInfoList(s); }
        return list;
    }

    static Dev Query(string path) {
        IntPtr h = CreateFile(path, 0, SHARE_RW, IntPtr.Zero, OPEN_EXISTING, 0, IntPtr.Zero);
        if (h == INVALID) return null;
        try {
            var a = new HIDD_ATTRIBUTES(); a.Size = Marshal.SizeOf(typeof(HIDD_ATTRIBUTES));
            if (!HidD_GetAttributes(h, ref a)) return null;
            IntPtr pp; if (!HidD_GetPreparsedData(h, out pp)) return null;
            try {
                var caps = new HIDP_CAPS();
                if (HidP_GetCaps(pp, ref caps) != HIDP_STATUS_SUCCESS) return null;
                return new Dev { Path = path, Vid = a.Vid, Pid = a.Pid,
                                 UsagePage = caps.UsagePage, Usage = caps.Usage,
                                 InLen = caps.InLen, OutLen = caps.OutLen };
            } finally { HidD_FreePreparsedData(pp); }
        } finally { CloseHandle(h); }
    }

    public static void PrintList() {
        foreach (var d in Enumerate())
            if (d.UsagePage >= 0xFF00)
                Console.WriteLine("  vid=0x" + d.Vid.ToString("x4") + " pid=0x" + d.Pid.ToString("x4") +
                                  "  usage=0x" + d.UsagePage.ToString("x4") + "/0x" + d.Usage.ToString("x4") +
                                  "  in=" + d.InLen + " out=" + d.OutLen);
    }

    static void WriteCommand(IntPtr h, ushort outLen, byte cmd, byte[] payload) {
        int n = outLen > 0 ? outLen : 65;
        byte[] buf = new byte[n];
        buf[0] = 0x00; buf[1] = 0xFF; buf[2] = cmd; buf[3] = (byte)payload.Length;
        int sum = 0xFF + cmd + payload.Length;
        for (int i = 0; i < payload.Length; i++) { buf[4 + i] = payload[i]; sum += payload[i]; }
        buf[4 + payload.Length] = (byte)(sum & 0xFF);
        uint w; WriteFile(h, buf, (uint)n, out w, IntPtr.Zero);
    }

    static int FindMagic(byte[] b, int len) {
        for (int o = 0; o <= 1 && o + 5 <= len; o++) if (b[o] == 0xA5 && b[o + 1] == 0x5A) return o;
        return -1;
    }

    public static int Record(ushort vid, ushort pid, double seconds, int maxFrames, string outPath) {
        Dev cmd = null, strm = null;
        foreach (var d in Enumerate()) {
            if (d.UsagePage != 0xFFCA) continue;
            if (vid != 0 && d.Vid != vid) continue;
            if (pid != 0 && d.Pid != pid) continue;
            if (d.Usage == 0x0002 && cmd == null) cmd = d;
            if (d.Usage == 0x0001 && strm == null) strm = d;
        }
        if (cmd == null || strm == null) {
            Console.WriteLine("ERROR: mai HID not found (command 0xFFCA/0x0002=" + (cmd != null) +
                              ", stream 0xFFCA/0x0001=" + (strm != null) + "). Is the device connected?");
            return -1;
        }
        Console.WriteLine("device vid=0x" + cmd.Vid.ToString("x4") + " pid=0x" + cmd.Pid.ToString("x4"));

        IntPtr hcmd = CreateFile(cmd.Path, GENERIC_WRITE, SHARE_RW, IntPtr.Zero, OPEN_EXISTING, 0, IntPtr.Zero);
        IntPtr hstr = CreateFile(strm.Path, GENERIC_READ, SHARE_RW, IntPtr.Zero, OPEN_EXISTING, 0, IntPtr.Zero);
        if (hcmd == INVALID || hstr == INVALID) {
            Console.WriteLine("ERROR: could not open the device (the Hub app may own it - close it and retry).");
            if (hcmd != INVALID) CloseHandle(hcmd);
            if (hstr != INVALID) CloseHandle(hstr);
            return -1;
        }

        int frames = 0;
        uint inLen = strm.InLen > 0 ? strm.InLen : 64u;
        IntPtr buf = Marshal.AllocHGlobal((int)inLen);
        byte[] tmp = new byte[inLen];
        try {
            WriteCommand(hcmd, cmd.OutLen, 0x09, new byte[] { 0x01 });   // enter RAW_34
            System.Threading.Thread.Sleep(250);

            int[][] parts = new int[4][];
            int curSeq = -1;
            var sw = Stopwatch.StartNew();
            using (var w = new StreamWriter(outPath, false)) {
                var head = new StringBuilder("t_ms");
                for (int c = 0; c < 34; c++) head.Append(",ch" + c.ToString("00"));
                w.WriteLine(head);
                while ((seconds <= 0 || sw.Elapsed.TotalSeconds < seconds) &&
                       (maxFrames <= 0 || frames < maxFrames)) {
                    uint got;
                    if (!ReadFile(hstr, buf, inLen, out got, IntPtr.Zero)) break;   // disconnect/error
                    if (got == 0) continue;
                    Marshal.Copy(buf, tmp, 0, (int)got);
                    int off = FindMagic(tmp, (int)got);
                    if (off < 0 || off + 5 > got) continue;
                    int seq = tmp[off + 2], part = tmp[off + 3], count = tmp[off + 4];
                    if (part < 0 || part >= 4 || count <= 0 || off + 5 + count * 2 > got) continue;
                    if (seq != curSeq) { curSeq = seq; parts = new int[4][]; }
                    int[] vals = new int[count];
                    for (int k = 0; k < count; k++) vals[k] = tmp[off + 5 + 2 * k] | (tmp[off + 6 + 2 * k] << 8);
                    parts[part] = vals;
                    bool all = true; foreach (var p in parts) if (p == null) { all = false; break; }
                    if (!all) continue;
                    var ch = new List<int>(); foreach (var p in parts) ch.AddRange(p);
                    parts = new int[4][];
                    if (ch.Count < 34) continue;
                    var row = new StringBuilder();
                    row.Append(Math.Round(sw.Elapsed.TotalMilliseconds, 1).ToString(CultureInfo.InvariantCulture));
                    for (int c = 0; c < 34; c++) { row.Append(','); row.Append(ch[c]); }
                    w.WriteLine(row);
                    frames++;
                    if (frames % 200 == 0)
                        Console.WriteLine("  ..." + frames + " frames (" + sw.Elapsed.TotalSeconds.ToString("0.0") + "s)");
                }
            }
        } finally {
            try { WriteCommand(hcmd, cmd.OutLen, 0x0B, new byte[0]); } catch {}   // exit debug
            Marshal.FreeHGlobal(buf);
            CloseHandle(hcmd); CloseHandle(hstr);
        }
        return frames;
    }
}
'@
}

function To-U16([string]$s) { if ($s) { [Convert]::ToUInt16(($s -replace '^0x',''), 16) } else { [uint16]0 } }

if ($List) { [MaiRaw34]::PrintList(); return }

if (-not $Out) { $Out = Join-Path $PSScriptRoot ("raw34_" + (Get-Date -Format "yyyyMMdd_HHmmss") + ".csv") }
Write-Host ""
Write-Host "Recording RAW_34 -> $Out"
Write-Host "Capturing $Seconds s. Touch each of the 34 zones (firmly, one at a time) during capture."
Write-Host ""

$n = [MaiRaw34]::Record((To-U16 $DeviceVid), (To-U16 $DevicePid), $Seconds, $MaxFrames, $Out)
Write-Host ""
if ($n -lt 0) { Write-Host "FAILED - see the message above."; exit 1 }
if ($n -eq 0) { Write-Host "NO FRAMES captured. If the Hub app is open it may own the device - close it and retry."; exit 1 }
Write-Host "Done: $n frames -> $Out"
Write-Host "Send that CSV back for analysis."
