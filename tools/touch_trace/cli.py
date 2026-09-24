"""Command line: py -B tools/touch_trace <command> ...

  info      what a capture holds (sources, boots, record kinds, identity)
  validate  transport integrity, bit-exact replay, clock fit (spec 5.3)
  replay    exact replay report, or a firmware what-if with --define,
            --threshold or --sheet against the recorded firmware
  report    report.html + zones/edges/notes/misses CSV
  synth     write a synthetic bench capture (no hardware needed)
  whatif    game-level what-if (spec 5.7): not implemented yet

A capture is a bench file (*.mtrc.gz, scripts/touch_hid_monitor.py --trace)
or an AquaMai session folder (UserData/AquaMai/InputTrace/<session>).
Analysis commands refuse a trace that fails validation unless --force.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import sys

from . import replay
from . import report
from . import synth
from . import trace_io as tio
from . import validate as val
from . import zones


def _algo_args(parser):
    parser.add_argument("--algo-file", help="replay this capsense_core.c instead of the one CFG_ID names")
    parser.add_argument("--header-file", help="capsense_internal.h to go with --algo-file")
    parser.add_argument("--algo-rev", help="replay capsense_core.c at this git revision")
    parser.add_argument("--fma", choices=sorted(replay.FMA_MODES), default=replay.DEFAULT_FMA,
                        help=argparse.SUPPRESS)
    parser.add_argument("--force", action="store_true",
                        help="continue on a failing validation or an unknown --define name")


def _load(path):
    try:
        return tio.load(path)
    except (OSError, tio.TraceFormatError) as exc:
        raise SystemExit(f"touch_trace: cannot read {path}: {exc}")


def _validate(capture, args, detail=False):
    return val.validate(capture, algo_file=args.algo_file, algo_rev=args.algo_rev,
                        header_file=args.header_file, fma=args.fma, detail=detail)


def _print_checks(validation):
    for c in validation.checks:
        scope = f" [{c.scope}]" if c.scope else ""
        print(f"{c.status.upper():4} {c.name}{scope}: {c.detail}")
    print(f"overall: {validation.status.upper()}")


def cmd_info(args):
    cap = _load(args.capture)
    print(f"{cap.origin} capture {cap.path}")
    if cap.origin == "bench":
        print("header:", json.dumps({k: v for k, v in cap.header.items() if k != "notes"}))
        for note in cap.header.get("notes") or []:
            print("  note:", note)
    for problem in cap.problems[:5]:
        print("problem:", problem)
    for source, reports in sorted(cap.mode1.items()):
        print(f"source {source}: {len(reports)} mode-1 reports")
    for seg in tio.segments(cap):
        ident = seg.identity()
        span = (min(seg.frames), max(seg.frames)) if seg.frames else None
        print(f"{seg.label}: {len(seg.reports)} trace reports, {len(seg.frames)} frames {span}, "
              f"{sum(c.complete for c in seg.ckpts.values())} checkpoints, "
              f"{sum(c.complete for c in seg.cfgs.values())} CFG sets, {len(seg.publishes)} PUBLISH, "
              f"{len(seg.statuses)} STATUS{', SIM' if seg.sim else ''}")
        print("  kinds:", tio.kind_counts(seg.reports))
        enc = tio.frame_encodings(seg)
        if enc["ABS12"] or enc["DELTA12"] or enc["P_undecodable"]:
            print("  frame records:", enc,
                  f"(FRAME_P not decodable by reason: {seg.p_undecodable})" if seg.p_undecodable else "")
        if ident:
            print(f"  firmware {'.'.join(map(str, ident['version']))} {ident['version_string']!r} "
                  f"git {ident['git_hash']} algo {ident['algo_hash']:08x} crc {ident['crc32']:08x} "
                  f"flags 0x{ident['id_flags']:02x}")
    if cap.game is not None:
        g = cap.game
        counts = {}
        for ev in g.events:
            counts[ev.kind_name] = counts.get(ev.kind_name, 0) + 1
        print("game records:", counts)
        session = (g.metadata or {}).get("session") or {}
        if session:
            print("session:", json.dumps(session)[:400])
    return 0


def cmd_validate(args):
    cap = _load(args.capture)
    v = _validate(cap, args)
    if args.json:
        print(json.dumps([c.__dict__ for c in v.checks], indent=1))
    else:
        _print_checks(v)
    return 0 if v.passed else 1


def _parse_sheet(path):
    text = Path(path).read_text(encoding="utf-8").strip()
    try:
        values = json.loads(text)
    except json.JSONDecodeError:
        values = [int(tok, 0) for tok in text.replace(",", " ").split()]
    if len(values) != 34 or any(not 0 <= int(v) < 34 for v in values):
        raise SystemExit(f"--sheet {path}: need 34 channel numbers 0..33")
    return tuple(int(v) for v in values)


def _variant(args, constants):
    variant = replay.Variant()
    for text in args.define or ():
        try:
            name, value = replay.parse_define(text, constants, force=args.force)
        except replay.DefineError as exc:
            raise SystemExit(f"touch_trace: {exc}")
        variant.defines[name] = value
    for text in args.threshold or ():
        zone, _, value = text.partition("=")
        try:
            variant.thresholds[zones.parse_zone(zone)] = int(value, 0)
        except ValueError as exc:
            raise SystemExit(f"touch_trace: --threshold {text}: {exc}")
    if args.sheet:
        variant.sheet = _parse_sheet(args.sheet)
    return variant


def _onsets(rows, index):
    """logical -> [row position of each 0->1 change] in bits column `index`."""
    out = {}
    prev = None
    for pos, row in enumerate(rows):
        bits = row[index]
        if prev is not None:
            rising = bits & ~prev
            for logical in range(34):
                if rising >> logical & 1:
                    out.setdefault(logical, []).append(pos)
        prev = bits
    return out


def variant_summary(run):
    rows = [r for r in run.rows if not r[3]]
    fw, var = _onsets(rows, 1), _onsets(rows, 2)
    summary = []
    for logical in range(34):
        a, b = fw.get(logical, []), var.get(logical, [])
        matched, shifts = 0, []
        used = set()
        for x in a:
            near = [y for y in b if abs(y - x) <= 2 and y not in used]
            if near:
                y = min(near, key=lambda y: abs(y - x))
                used.add(y)
                matched += 1
                shifts.append(y - x)
        differ = sum(1 for r in rows if (r[1] ^ r[2]) >> logical & 1)
        if differ or matched != len(a) or matched != len(b):
            summary.append({"zone": zones.name(logical), "firmware_onsets": len(a),
                            "variant_onsets": len(b), "matched": matched,
                            "firmware_only": len(a) - matched, "variant_only": len(b) - len(used),
                            "mean_shift_frames": round(sum(shifts) / len(shifts), 2) if shifts else "",
                            "frames_differing": differ})
    return summary


def cmd_replay(args):
    cap = _load(args.capture)
    v = _validate(cap, args)
    _print_checks(v)
    wants_variant = args.define or args.threshold or args.sheet
    if not wants_variant:
        return 0 if v.passed else 1
    if not v.passed and not args.force:
        print("touch_trace: the trace does not replay exactly; a what-if would compare against "
              "a wrong baseline (use --force to run anyway)")
        return 1
    out_rows = []
    for sr in v.segments:
        if sr.engine is None:
            continue
        variant = _variant(args, sr.engine.referenced)
        engine = sr.engine
        if variant.defines:
            # keeps the recorded CFG_CONST values; the what-if overrides on top
            engine = sr.engine.derive(defines=variant.defines)
        run = replay.run_variant(sr.segment, engine, variant)
        print(f"\n{sr.segment.label}: variant {variant.describe()} from frame {run.start}, "
              f"{len(run.rows)} frames ({sum(1 for r in run.rows if r[3])} approximate: after a "
              f"recording gap or a stall near the stale timeout, excluded below); "
              f"ops R{run.ops['R']} S{run.ops['S']} C{run.ops['C']}")
        summary = variant_summary(run)
        if not summary:
            print("  no difference")
        for row in summary:
            print("  " + ", ".join(f"{k}={v}" for k, v in row.items()))
        for fs, fw_bits, var_bits, approx in run.rows:
            if fw_bits != var_bits:
                out_rows.append({"boot": sr.segment.label, "frame_seq": fs,
                                 "firmware": zones.mask_names(fw_bits),
                                 "variant": zones.mask_names(var_bits), "approximate": int(approx)})
    if args.csv and out_rows:
        with open(args.csv, "w", newline="", encoding="utf-8") as out:
            writer = csv.DictWriter(out, fieldnames=list(out_rows[0]))
            writer.writeheader()
            writer.writerows(out_rows)
        print(f"wrote {len(out_rows)} differing frames to {args.csv}")
    return 0


def cmd_report(args):
    cap = _load(args.capture)
    v = _validate(cap, args, detail=True)
    _print_checks(v)
    if not v.passed and not args.force:
        print("touch_trace: validation failed; fix the source selection or use --force")
        return 1
    analysis = report.analyze(cap, v)
    written = report.write(analysis, cap, args.out)
    print(f"wrote {', '.join(written)} to {args.out}")
    return 0


def cmd_synth(args):
    scenario = synth.Scenario(seed=args.seed, frames=args.frames,
                              second_boot_frames=args.second_boot, sim=args.sim,
                              frame_p=args.frame_p)
    result = synth.generate(scenario)
    synth.write(args.out, result)
    print(f"wrote {len(result.records)} reports to {args.out}")
    return 0


def cmd_whatif(_args):
    print("touch_trace: the game-pipeline what-if (spec 5.7) is not implemented yet; "
          "`replay --threshold/--define/--sheet` gives the firmware-side answer")
    return 2


def main(argv=None):
    # A Chinese Windows console is GBK: never let a zone name or a path in
    # someone's capture crash the output.
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(errors="replace")
        except (AttributeError, ValueError):
            pass
    parser = argparse.ArgumentParser(prog="touch_trace", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("info")
    p.add_argument("capture")
    p.set_defaults(func=cmd_info)
    p = sub.add_parser("validate")
    p.add_argument("capture")
    p.add_argument("--json", action="store_true")
    _algo_args(p)
    p.set_defaults(func=cmd_validate)
    p = sub.add_parser("replay")
    p.add_argument("capture")
    p.add_argument("--define", action="append", metavar="NAME=VALUE",
                   help="override one constant capsense_core.c reads, by its exact name")
    p.add_argument("--threshold", action="append", metavar="ZONE=VALUE",
                   help="override one zone's threshold (A1..E8 or 0..33)")
    p.add_argument("--sheet", help="34 channel numbers (JSON list or whitespace separated)")
    p.add_argument("--csv", help="write the frames where the variant differs")
    _algo_args(p)
    p.set_defaults(func=cmd_replay)
    p = sub.add_parser("report")
    p.add_argument("capture")
    p.add_argument("--out", required=True)
    _algo_args(p)
    p.set_defaults(func=cmd_report)
    p = sub.add_parser("synth")
    p.add_argument("out")
    p.add_argument("--frames", type=int, default=1200)
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--second-boot", type=int, default=0)
    p.add_argument("--sim", action="store_true")
    p.add_argument("--frame-p", action="store_true",
                   help="write plain frames as one-report FRAME_P where the firmware would")
    p.set_defaults(func=cmd_synth)
    p = sub.add_parser("whatif")
    p.set_defaults(func=cmd_whatif)
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
