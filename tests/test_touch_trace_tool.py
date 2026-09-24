"""The offline touch-trace tool (tools/touch_trace) end to end, no hardware.

Synthetic captures are made the way the firmware would make them
(tools/touch_trace/synth.py: the real decision via the native replay, the
spec's producer rules, every report encoded per the wire-format contract),
then decoded, split into boots, replayed and clock-fitted, and must come out
exact against the generator's truth. The AquaMai loader is exercised with a
session folder written per the export contract.
"""
import collections
import gzip
import importlib.util
import io
import os
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from touch_trace import aquamai as aq  # noqa: E402
from touch_trace import classify, cli, clockfit, joins, replay, report, synth, zones  # noqa: E402
from touch_trace import trace_io as tio  # noqa: E402
from touch_trace import validate as val  # noqa: E402

FW_TEST_REV = os.environ.get("FW_TEST_REV")


def working_engine():
    return replay.Engine(replay.working_tree_source())


class WireFormatTests(unittest.TestCase):
    def reports(self):
        raw = list(range(1000, 1034))
        payload = bytes(range(256)) + bytes(32)
        return {
            tio.FRAME_A: tio.body_frame_a(raw),
            tio.FRAME_B: tio.body_frame_b(raw, rx_us=0xFFFFFF00, touch_bits=(1 << 33) | 5,
                                          publish_delay_us=70000, reset_epoch=3, stale_epoch=4,
                                          config_epoch=5, flags=0xE1, isr_frames=0x12345,
                                          snapshot_seq=0xDEADBEEF, game_path=0x24, lease_epoch=7,
                                          boot_id=0xABCD1234, pub_epoch=9, send_fn=0xFFFF),
            tio.PUBLISH: tio.body_publish(2, 9, 77, 0, 123456, 3, 4),
            tio.CFG_ID: tio.body_cfg_id("662da98a", (1, 7, 0), 0x15, 0xCAFEF00D, 0xDD2B092C,
                                        0xABCD1234, "v1.7.0-beta.2-3-g662da98a-dirty-long"),
            tio.CFG_SHEET: tio.body_cfg_sheet(synth.DEFAULT_SHEET, 5, 7, 0x03, 1, 2, 0),
            tio.CFG_THR_A: tio.body_thr_a(list(range(2000, 2034))),
            tio.CFG_THR_B: tio.body_thr_b(list(range(2000, 2034)), 5),
            tio.CFG_CONST: tio.body_cfg_const(list(range(24))),
            tio.STATUS: tio.body_status(uptime_ms=5, boot_id=0xABCD1234, last_touch_seq=9,
                                        frames_suppressed_total=11, link_flags=3),
            **{tio.CKPT_BASE + k: tio.body_ckpt_part(payload, k) for k in range(6)},
        }

    def test_every_kind_round_trips_and_keeps_the_rejection_bytes(self):
        for kind, body in self.reports().items():
            wire = tio.encode_report(kind, 250, 0x1_0000_0005, 0x1_2345_6789, body)
            self.assertEqual(len(wire), 64)
            # Affine v1.1.2 and the Hub reject mode != 1, byte 5 != 2 and byte 7 == 0.
            self.assertEqual((wire[0], wire[1], wire[2], wire[5], wire[7]), (0x31, 1, 2, 0, 0))
            report = tio.decode_report(wire, 42, 3)
            self.assertEqual((report.kind, report.trace_seq, report.frame_seq, report.send_us),
                             (kind, 250, 5, 0x2345_6789))
        b = tio.decode_report(tio.encode_report(tio.FRAME_B, 0, 1, 2, self.reports()[tio.FRAME_B]))
        self.assertEqual(b.fields["raw_hi"], tuple(range(1024, 1034)))
        self.assertEqual(b.fields["touch_bits"], (1 << 33) | 5)
        self.assertEqual(b.fields["publish_delay_us"], 0xFFFF)
        self.assertEqual(b.fields["isr_frames"], 0x2345)
        self.assertEqual(b.fields["boot_id16"], 0x1234)
        self.assertEqual(b.fields["send_fn"], 0x3FFF)       # bits 14-15 never set
        ident = tio.decode_report(tio.encode_report(tio.CFG_ID, 0, 1, 2, self.reports()[tio.CFG_ID]))
        self.assertTrue(ident.fields["id_flags"] & tio.ID_FLAG_VERSION_TRUNCATED)
        self.assertEqual(ident.fields["version_string"], "v1.7.0-beta.2-3-g662da98")
        status = tio.decode_report(tio.encode_report(tio.STATUS, 0, 1, 2, self.reports()[tio.STATUS]))
        self.assertEqual((status.fields["boot_id"], status.fields["last_touch_seq"],
                          status.fields["frames_suppressed_total"], status.fields["link_flags"]),
                         (0xABCD1234, 9, 11, 3))
        with self.assertRaises(tio.TraceFormatError):
            bad = bytearray(tio.encode_report(tio.FRAME_A, 0, 1, 2, b""))
            bad[5] = 2
            tio.decode_report(bytes(bad))

    def test_other_format_versions_are_refused(self):
        """trace_format 3 would be decoded with format-2 offsets and no
        message: it fails validation instead. So do a bench file or an AquaMai
        export of another version."""
        newer = bytearray(tio.encode_report(tio.STATUS, 0, 1, 2, tio.body_status()))
        newer[6] = 3
        with self.assertRaises(tio.UnsupportedFormatError):
            tio.decode_report(bytes(newer))
        cap = tio.Capture(origin="bench", path="t", header={})
        cap.add_report(bytes(newer), 1)
        cap.add_report(tio.encode_report(tio.STATUS, 1, 1, 3, tio.body_status()), 2)
        self.assertEqual(cap.unsupported, {"trace_format 3 (this tool reads 1 and 2)": 1})
        self.assertEqual(len(cap.reports[0]), 1)
        v = val.validate(cap)
        self.assertFalse(v.passed)
        self.assertEqual([c.status for c in v.checks if c.name == "format"], [val.FAIL])
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "t.mtrc.gz"
            tio.write_bench_capture(path, {"format": 2}, [])
            with self.assertRaises(tio.UnsupportedFormatError):
                tio.read_bench_capture(path)
            for name, chart, meta in (("meta", None, {"schema_version": 2}),
                                      ("chart", {"schema_version": 2}, {"schema_version": 1})):
                folder = Path(tmp) / name
                aq.write(folder, {"frequency": 10_000_000}, [], chart=chart, metadata=meta)
                with self.assertRaises(tio.UnsupportedFormatError):
                    aq.load(folder)

    def test_mode1_reports_are_not_trace_reports(self):
        m1 = tio.encode_mode1(3, 1, list(range(17)), 1234, 0b101, 99)
        self.assertIsNone(tio.decode_report(m1))
        m = tio.decode_mode1(m1)
        self.assertEqual((m.stream_seq, m.part, m.first_logical, m.values[16], m.touch_bits,
                          m.snapshot_seq), (3, 1, 17, 16, 0b101, 99))

    def test_bench_file_round_trip_and_truncation(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "t.mtrc.gz"
            records = [(1000, tio.encode_report(tio.STATUS, 0, 0, 5, tio.body_status())),
                       (2000, tio.encode_mode1(0, 0, [0] * 17, 1, 0, 0))]
            tio.write_bench_capture(path, {"notes": ["lease op=2"]}, records)
            cap = tio.read_bench_capture(path)
            self.assertEqual(cap.header["clock"], "perf_counter_ns")
            self.assertEqual(cap.header["notes"], ["lease op=2"])
            self.assertEqual(len(cap.reports[0]), 1)
            self.assertEqual(cap.reports[0][0].host_ns, 1000)
            self.assertEqual(len(cap.mode1[0]), 1)
            data = gzip.decompress(path.read_bytes())
            path.write_bytes(gzip.compress(data[:-20]))
            self.assertTrue(tio.read_bench_capture(path).problems)

    def test_boots_split_on_reset_and_on_boot_id(self):
        def status(boot, send, host):
            return tio.decode_report(tio.encode_report(tio.STATUS, 0, 1, send,
                                                       tio.body_status(boot_id=boot)), host)

        def frame_a(send, host):
            return tio.decode_report(tio.encode_report(tio.FRAME_A, 0, 1, send, b""), host)

        # send_us runs backwards: a reset, whatever the ids say
        reports = [status(1, 100, 1), frame_a(200, 2), status(1, 50, 3)]
        self.assertEqual([len(b) for b in tio._split_boots(reports)], [2, 1])
        # a wrap runs forwards modulo 2^32: one boot
        reports = [status(1, tio.U32 - 10, 1), frame_a(5, 2)]
        self.assertEqual([len(b) for b in tio._split_boots(reports)], [2])
        # a new boot_id while send_us still grows: cut at the largest host gap
        reports = [status(1, 100, 1_000), frame_a(200, 2_000), frame_a(300, 3_000_000),
                   status(2, 400, 3_001_000)]
        self.assertEqual([len(b) for b in tio._split_boots(reports)], [2, 2])


@unittest.skipIf(FW_TEST_REV, "synthetic captures model the working tree's firmware")
class SyntheticCaptureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.tmp.cleanup)
        cls.engine = working_engine()
        cls.scenario = synth.Scenario(second_boot_frames=260, rx_glitch_at=700)
        cls.truth = synth.generate(cls.scenario, cls.engine)
        cls.path = Path(cls.tmp.name) / "synthetic.mtrc.gz"
        synth.write(cls.path, cls.truth)
        cls.capture = tio.read_bench_capture(cls.path)
        cls.validation = val.validate(cls.capture, detail=True)

    def test_capture_decodes_into_two_boots(self):
        self.assertEqual(self.capture.problems, [])
        segs = [sr.segment for sr in self.validation.segments]
        self.assertEqual([s.boot_id for s in segs], [b.boot_id for b in self.truth.boots])
        for seg, boot in zip(segs, self.truth.boots):
            self.assertEqual(sorted(seg.frames), [i + 1 for i in boot.recorded])
            self.assertEqual(seg.orphans, {})
            self.assertEqual(tio.trace_seq_gaps(seg.reports), 0)

    def test_replay_is_exact_and_matches_the_truth(self):
        self.assertTrue(self.validation.passed, [c.__dict__ for c in self.validation.checks])
        first, second = self.validation.segments
        rep = first.replay
        self.assertTrue(rep.exact)
        # lease start and the loss recovery are the two restarts; the reset,
        # the stale release and the config change replay inside a span
        self.assertEqual(len(rep.spans), 2)
        self.assertEqual(rep.ops, {"R": 1, "S": 1, "C": 1})
        self.assertGreaterEqual(rep.ckpts_matched, 15)
        self.assertEqual(rep.unsynced_frames, 0)
        boot = self.truth.boots[0]
        for fs, bits in rep.bits.items():
            self.assertEqual(bits, boot.bits[fs - 1], fs)
        for fs, state in rep.states.items():
            self.assertEqual(state[:tio.CKPT_COMPARED], boot.states[fs - 1][:tio.CKPT_COMPARED], fs)
        self.assertTrue(second.replay.exact)
        self.assertEqual(len(second.replay.spans), 1)
        # FW_GIT_HASH (HEAD) when its capsense_core.c is the recorded blob, else
        # the working tree: either way the core the capture was made with
        self.assertEqual(first.algo.core, replay.working_tree_source().core)
        self.assertTrue(first.algo.reliable)

    def test_clock_fit_recovers_the_drift(self):
        for sr in self.validation.segments:
            fit = sr.fit
            # the slope is only as good as ~100 us of envelope spread over the span
            span_s = (sr.segment.send_us[-1] - sr.segment.send_us[0]) / 1e6
            self.assertLess(abs(fit.drift_ppm - self.scenario.drift_ppm), max(3.0, 100 / span_s))
            self.assertLess(fit.residual_us["p1"], 100)
            self.assertLess(abs(fit.sof["diff_ppm"]), 60)
        fit = self.validation.segments[0].fit
        self.assertLess(abs(fit.quantile_slope_ppm), 5)

    def test_rx_stamp_glitch_is_corrected(self):
        seg = self.validation.segments[0].segment
        boot = self.truth.boots[0]
        self.assertIsNotNone(boot.rx_glitch)
        self.assertEqual(seg.us_base, 0)
        rx, fixed = clockfit.correct_rx_glitches({fs: f.rx_us for fs, f in seg.frames.items()},
                                                 seg.us_base)
        self.assertEqual(fixed, 1)
        fs = boot.rx_glitch + 1
        self.assertEqual(rx[fs] - seg.frames[fs].rx_us, 1000)
        self.assertEqual(rx[fs], boot.rx_us[boot.rx_glitch])

    def test_zone_deltas_are_what_the_firmware_compares(self):
        """B/C/E are stateless: touched exactly when raw minus the baseline the
        frame left behind exceeds the threshold. Holds this for every replayed
        frame, so zone_deltas, the ghost check and the Q7 statistics are in
        the firmware's own units."""
        sr = self.validation.segments[0]
        seg, states = sr.segment, sr.replay.states
        configs = joins.frame_configs(seg)
        checked = touched = 0
        for logical in range(zones.ZONE_COUNT):
            if zones.is_hold(logical):
                continue
            for fs, delta in joins.zone_deltas(seg, states, logical).items():
                bit = seg.frames[fs].bits >> logical & 1
                self.assertEqual(bool(bit), delta > configs[fs].thresholds[logical], (fs, logical, delta))
                checked += 1
                touched += bit
        self.assertGreater(checked, 15_000)
        self.assertGreater(touched, 50)

    def test_mode1_join_and_publish_markers(self):
        analysis = report.analyze(self.capture, self.validation)
        sa = analysis.segments[0]
        self.assertGreater(sa.mode1.matched, 5000)
        self.assertEqual(sa.mode1.mismatched, [])
        self.assertEqual(sorted(p.kind for p in sa.pubs if p.kind != "frame"), ["reset", "stale"])
        self.assertLess(clockfit.quantile(sa.mode1.latency_us, 0.5), 10_000)
        health = sa.health
        self.assertEqual((health["resets"], health["stale_releases"], health["config_changes"]), (1, 1, 1))
        self.assertTrue(any(r["presses"] for r in sa.zones))
        self.assertTrue(all(r["resolution_bits"] == 16 for r in sa.resolution))
        # a mode-1 report that disagrees with the publish it carries is a phantom
        m = self.capture.mode1[0][4000]
        bad = tio.decode_mode1(tio.encode_mode1(m.stream_seq, m.part, m.values, m.tick_ms,
                                                m.touch_bits ^ (1 << 12), m.snapshot_seq), m.host_ns)
        join = joins.join_mode1([bad], sa.pubs)
        self.assertEqual(len(join.mismatched), 1)
        ghosts = classify.ghosts(sa.result.segment, [], {}, join)
        self.assertEqual(ghosts[0]["class"], "G-PHANTOM")

    def test_a_wrong_bit_is_reported_as_the_first_divergence(self):
        cap = tio.read_bench_capture(self.path)
        seg = tio.segments(cap)[0]
        target = sorted(seg.frames)[300]
        for r in cap.reports[0]:
            if r.kind == tio.FRAME_B and r.frame_seq == target:
                r.fields["touch_bits"] ^= 1 << zones.INDEX["E3"]
        v = val.validate(cap)
        self.assertFalse(v.passed)
        rep = v.segments[0].replay
        self.assertEqual((rep.divergences[0].frame_seq, rep.divergences[0].detail), (target, ["E3"]))
        self.assertEqual(rep.frames_checked - rep.frames_matched, 1)

    def test_a_wrong_raw_value_fails_at_the_next_checkpoint(self):
        cap = tio.read_bench_capture(self.path)
        seg = tio.segments(cap)[0]
        ckpt = sorted(fs for fs, c in seg.ckpts.items() if fs > 300)[0]
        for r in cap.reports[0]:
            if r.kind == tio.FRAME_A and r.frame_seq == ckpt - 3:
                raw = list(r.fields["raw_lo"])
                raw[9] += 200      # channel 9 = B2: moves its baseline, not its bit
                r.fields["raw_lo"] = tuple(raw)
        rep = val.validate(cap).segments[0].replay
        kinds = {d.what for d in rep.divergences}
        self.assertIn("checkpoint", kinds)
        first = next(d for d in rep.divergences if d.what == "checkpoint")
        self.assertEqual(first.frame_seq, ckpt)
        self.assertIn("baseline[9]", first.detail)

    def test_cfg_const_drives_the_replay(self):
        """A CFG_CONST value the firmware did not run with: the replay builds
        with it, so the divergence shows up as a replay failure, and the header
        difference is only a note."""
        cap = tio.read_bench_capture(self.path)
        for r in cap.reports[0]:
            if r.kind == tio.CFG_CONST:
                values = list(r.fields["consts"])
                values[tio.CFG_CONST_NAMES.index("CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES")] = 3
                r.fields["consts"] = tuple(values)
        v = val.validate(cap)
        self.assertFalse(v.passed)
        checks = {(c.name, c.scope): c for c in v.checks}
        scope = v.segments[0].segment.label
        self.assertEqual(checks[("constants", scope)].status, val.PASS)
        self.assertIn("CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES: firmware 3, header 2",
                      checks[("constants", scope)].detail)
        self.assertEqual(checks[("replay", scope)].status, val.FAIL)
        self.assertEqual(v.segments[0].engine.effective_constants["CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES"], 3)

    def test_cfg_const_records_of_one_boot_must_agree(self):
        cap = tio.read_bench_capture(self.path)
        const = next(r for r in cap.reports[0] if r.kind == tio.CFG_CONST)
        const.fields["consts"] = (const.fields["consts"][0] + 1,) + const.fields["consts"][1:]
        v = val.validate(cap)
        self.assertTrue(any(c.name == "constants" and c.status == val.FAIL and "disagree" in c.detail
                            for c in v.checks))

    def test_variant_threshold_changes_edges(self):
        sr = self.validation.segments[0]
        same = replay.run_variant(sr.segment, sr.engine, replay.Variant())
        self.assertTrue(all(fw == var for _, fw, var, approx in same.rows if not approx))
        low = replay.run_variant(sr.segment, sr.engine, replay.Variant(thresholds={9: 400}))
        self.assertTrue(any((fw ^ var) >> 9 & 1 for _, fw, var, _ in low.rows))
        summary = cli.variant_summary(low)
        self.assertEqual({row["zone"] for row in summary}, {"B2"})

    def test_cli_commands(self):
        with redirect_stdout(io.StringIO()) as out:
            self.assertEqual(cli.main(["validate", str(self.path)]), 0)
            self.assertEqual(cli.main(["info", str(self.path)]), 0)
            self.assertEqual(cli.main(["whatif"]), 2)
            for define in ("CAPSENSE_TOUCH_ENTER_CONFIRM=2",
                           # in the header, never read by capsense_core.c
                           "CAPSENSE_AMBIGUOUS_CHECKSUM_LOCK_FRAMES=1"):
                with self.assertRaises(SystemExit):
                    cli.main(["replay", str(self.path), "--define", define])
            self.assertEqual(cli.main(["replay", str(self.path), "--define",
                                       "CAPSENSE_LINK_STALE_RELEASE_MS=600"]), 0)
            self.assertEqual(cli.main(["replay", str(self.path), "--threshold", "B2=400"]), 0)
            target = Path(self.tmp.name) / "report"
            self.assertEqual(cli.main(["report", str(self.path), "--out", str(target)]), 0)
        self.assertIn("overall: WARN", out.getvalue())
        for name in ("report.html", "zones.csv", "edges.csv"):
            self.assertTrue((target / name).is_file(), name)
        self.assertIn("Touch trace report", (target / "report.html").read_text(encoding="utf-8"))

    def test_package_runs_as_a_directory(self):
        proc = subprocess.run([sys.executable, "-B", str(ROOT / "tools" / "touch_trace"), "info",
                               str(self.path)], capture_output=True, text=True, timeout=60)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("boot 1234abcd", proc.stdout)


@unittest.skipIf(FW_TEST_REV, "synthetic captures model the working tree's firmware")
class SimCaptureTests(unittest.TestCase):
    def test_sim_frames_replay_but_stay_out_of_rate_statistics(self):
        truth = synth.generate(synth.Scenario(frames=250, sim=True, reset_at=None, stale_at=None,
                                              config_at=None, loss_at=None, mode1=False))
        cap = tio.Capture(origin="bench", path="sim", header={})
        for host_ns, report_bytes in truth.records:
            cap.add_report(report_bytes, host_ns)
        v = val.validate(cap)
        self.assertTrue(v.passed)
        seg = v.segments[0].segment
        self.assertTrue(seg.sim)
        self.assertTrue(v.segments[0].replay.exact)
        self.assertEqual(classify.frame_intervals(seg), ([], 0))


RELEASE = "CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES"


def _capture(truth):
    cap = tio.Capture(origin="bench", path="synthetic", header={})
    for host_ns, report_bytes in truth.records:
        cap.add_report(report_bytes, host_ns)
    return cap


@unittest.skipIf(FW_TEST_REV, "synthetic captures model the working tree's firmware")
class TunedBuildTests(unittest.TestCase):
    def test_a_build_with_a_tuned_header_replays_exactly(self):
        """The recording firmware differs only in capsense_internal.h, so
        FW_ALGO_HASH still finds its capsense_core.c; the replay must build
        with the CFG_CONST values, not with this tree's header."""
        engine = replay.Engine(replay.working_tree_source(), defines={RELEASE: 3})
        truth = synth.generate(synth.Scenario(frames=500, config_at=None, loss_at=None, mode1=False),
                               engine=engine)
        v = val.validate(_capture(truth))
        self.assertTrue(v.passed, [c.__dict__ for c in v.checks])
        sr = v.segments[0]
        self.assertTrue(sr.replay.exact and sr.replay.replayable)
        self.assertEqual(sr.engine.effective_constants[RELEASE], 3)
        self.assertEqual(sr.const_problems, [f"{RELEASE}: firmware 3, header 2"])
        # the header's own value would not have replayed this capture
        header_only = replay.walk(sr.segment, replay.Engine(sr.algo))
        self.assertFalse(header_only.exact)


@unittest.skipIf(FW_TEST_REV, "synthetic captures model the working tree's firmware")
class StaleVariantTests(unittest.TestCase):
    """A 500 ms link stall before frame index 200 with an A4 press held at
    full strength on frames 190..199 (the second press fills the first one's
    ramp-down, so the hold is not already confirming its release); the
    variant's stale releases come from the stall, not from the recorded
    stale_epoch."""
    STALL = 200

    def capture(self, amplitude, thresholds=(2000,) * 34):
        truth = synth.generate(synth.Scenario(
            frames=300, presses=[(3, 190, 10, amplitude), (3, 199, 1, amplitude)],
            thresholds=thresholds, stale_at=self.STALL, reset_at=None, config_at=None, loss_at=None,
            mode1=False))
        v = val.validate(_capture(truth))
        self.assertTrue(v.passed, [c.__dict__ for c in v.checks])
        return v.segments[0]

    @staticmethod
    def a4(run, fs):
        row = next(r for r in run.rows if r[0] == fs)
        return row[1] >> 3 & 1, row[2] >> 3 & 1, row[3]

    def test_stale_timeout_is_a_what_if(self):
        sr = self.capture(5000)
        after = self.STALL + 1                      # frame_seq of the first frame after the stall
        self.assertEqual(sr.segment.frames[after].epochs[1], 1)
        same = replay.run_variant(sr.segment, sr.engine, replay.Variant())
        self.assertEqual(same.ops["S"], 1)
        self.assertTrue(all(fw == var and not approx for _, fw, var, approx in same.rows))
        for timeout, stalls in ((50, 1), (600, 0)):
            variant = replay.Variant(defines={replay.STALE_MS: timeout})
            run = replay.run_variant(sr.segment, sr.engine.derive(defines=variant.defines), variant)
            self.assertEqual(run.ops["S"], stalls, timeout)
            differing = [fs for fs, fw, var, _ in run.rows if fw != var]
            # without the stale release A4 stays in release-confirm one frame longer
            self.assertEqual(differing, [] if stalls else [after], timeout)
            if not stalls:
                self.assertEqual(self.a4(run, after), (0, 1, False))

    def test_a_stall_the_firmware_had_nothing_to_release_still_releases_the_variant(self):
        thresholds = tuple(4000 if logical == 3 else 2000 for logical in range(34))
        sr = self.capture(3000, thresholds)
        self.assertEqual({f.epochs[1] for f in sr.segment.frames.values()}, {0})
        variant = replay.Variant(thresholds={3: 1000})
        run = replay.run_variant(sr.segment, sr.engine, variant)
        self.assertEqual(run.ops["S"], 1)
        self.assertEqual(self.a4(run, self.STALL), (0, 1, False))        # held by the variant
        self.assertEqual(self.a4(run, self.STALL + 1), (0, 0, False))    # released by the stall
        # the same variant with a timeout the 530 ms gap does not reach
        variant.defines = {replay.STALE_MS: 600}
        run = replay.run_variant(sr.segment, sr.engine.derive(defines=variant.defines), variant)
        self.assertEqual(run.ops["S"], 0)
        self.assertEqual(self.a4(run, self.STALL + 1), (0, 1, False))    # confirming its release

    def test_link_stalled_rules(self):
        def frame(fs, rx_ms, stale=0, pub=0):
            return tio.Frame(frame_seq=fs, raw=(0,) * 34, bits=0,
                             b={"reset_epoch": 0, "stale_epoch": stale, "config_epoch": 0,
                                "pub_epoch": pub},
                             send_us=0, host_ns=0, rx_us=int(rx_ms * 1000))
        a = frame(1, 0)
        self.assertEqual(replay.link_stalled(a, frame(2, 530, pub=1), 400, 400), (True, False))
        self.assertEqual(replay.link_stalled(a, frame(2, 530), 400, 400), (False, False))
        self.assertEqual(replay.link_stalled(a, frame(2, 530, pub=1), 400, 600), (False, False))
        self.assertEqual(replay.link_stalled(a, frame(2, 530), 400, 500), (True, False))
        self.assertEqual(replay.link_stalled(a, frame(2, 530), 400, 529), (True, True))
        # not consecutive: the rx gap spans several frames, the recorded evidence decides
        self.assertEqual(replay.link_stalled(a, frame(5, 530, stale=1), 400, 600), (True, False))


@unittest.skipIf(FW_TEST_REV, "synthetic captures model the working tree's firmware")
class LongUptimeTests(unittest.TestCase):
    def test_rx_glitch_is_found_after_the_microsecond_counter_wrapped(self):
        """touch_trace_now_us() is (ms * 1000 + CNT) mod 2^32: after 71.6 min
        rx % 1000 is not the counter part. The capture starts 143 min after
        boot and wraps again 10 s in; STATUS uptime gives the wraps."""
        truth = synth.generate(synth.Scenario(
            frames=600, boot_uptime_us=2 * tio.U32 - 10_000_000, rx_glitch_at=380, reset_at=None,
            stale_at=None, config_at=None, loss_at=None, mode1=False))
        boot = truth.boots[0]
        self.assertIsNotNone(boot.rx_glitch)
        v = val.validate(_capture(truth))
        self.assertTrue(v.passed, [c.__dict__ for c in v.checks])
        seg = v.segments[0].segment
        self.assertEqual(seg.us_base, tio.U32)
        stamps = {fs: f.rx_us for fs, f in seg.frames.items()}
        rx, fixed = clockfit.correct_rx_glitches(stamps, seg.us_base)
        self.assertEqual(fixed, 1)
        for fs in stamps:
            self.assertEqual(rx[fs] + seg.us_base, boot.rx_us[fs - 1], fs)
        self.assertEqual(clockfit.correct_rx_glitches(stamps, 0)[1], 0)      # the bug: wrong base
        self.assertEqual(clockfit.correct_rx_glitches(stamps)[1], 1)         # pair alone
        self.assertEqual(classify.frame_intervals(seg)[1], 1)


class ClockStepTests(unittest.TestCase):
    """The device µs are the HAL ms tick * 1000 + TIM2. On the bench board a
    settings flash write (0x06) stalled the CPU and set the device clock back
    by about 20 ms each time, at an unchanged rate: one line through such a
    capture put residuals at p50 10.7 ms and the SOF check off by 1700 ppm."""

    DRIFT = 750e-6

    def samples(self, steps=(), gap=None, seconds=30.0, seed=7):
        import random
        rng = random.Random(seed)
        out, fns = [], []
        t_us = 0.0
        while t_us < seconds * 1e6:
            t_us += 5000 + rng.randrange(-300, 300)
            if gap and gap[0] <= t_us < gap[1]:
                continue
            lost = sum(size for at, size in steps if t_us >= at)
            device = int(t_us * (1 - self.DRIFT)) - lost + 1_000_000
            host_ms = int(t_us // 1000) + 1 + rng.choice((0, 0, 0, 1))  # next USB frame, sometimes one later
            host_ns = 5_000_000_000 + host_ms * 1_000_000 + rng.randrange(0, 300_000)
            out.append((device, host_ns))
            fns.append((device, 0x2000 | (int(t_us // 1000) & 0x7FF)))
        return out, fns

    def test_steps_are_found_and_fitted_piecewise(self):
        samples, fns = self.samples(steps=((10e6, 20_000), (22e6, 21_000)))
        fit = clockfit.fit(samples, fns)
        self.assertEqual(fit.method, "steps")
        self.assertEqual([round(j / 1000) for _, j in fit.steps], [20, 21])
        for (at, _), want in zip(fit.steps, (10e6, 22e6)):
            self.assertLess(abs(fit.s0 + at - (want * (1 - self.DRIFT) + 1_000_000)), 20_000)
        self.assertLess(fit.residual_us["p99"], 3000)
        self.assertLess(abs(fit.drift_ppm - self.DRIFT * 1e6 / (1 - self.DRIFT)), 30)
        self.assertLess(abs(fit.sof["diff_ppm"]), 50)
        # host time maps back to the right device time on both sides of a step
        for device, host_ns in samples[::200]:
            self.assertLess(abs(fit.to_host_ns(device) - host_ns), 3_000_000)

    def test_no_step_without_one(self):
        for gap in (None, (8e6, 9.5e6)):        # a lease lapse leaves a gap, not a step
            samples, fns = self.samples(gap=gap)
            fit = clockfit.fit(samples, fns)
            self.assertEqual(fit.steps, [])
            self.assertNotEqual(fit.method, "steps")
            self.assertLess(fit.residual_us["p99"], 3000)


@unittest.skipIf(FW_TEST_REV, "synthetic captures model the working tree's firmware")
class MarginalGhostTests(unittest.TestCase):
    def test_marginal_b_touch_is_seen_in_firmware_units(self):
        """B1 at threshold 300 and a two-frame +420 bump on a quiet channel:
        the firmware moves the baseline to b + 84 first, so it compares 336 and
        touches for one frame. In raw - old baseline units the peak (420)
        would be over 1.25 x 300 and G-MARGINAL could never fire."""
        thresholds = tuple(300 if logical == 8 else 2000 for logical in range(34))
        truth = synth.generate(synth.Scenario(
            frames=120, quiet=True, thresholds=thresholds, presses=[(8, 60, 2, 840)], reset_at=None,
            stale_at=None, config_at=None, loss_at=None, mode1=False))
        v = val.validate(_capture(truth), detail=True)
        self.assertTrue(v.passed, [c.__dict__ for c in v.checks])
        sr = v.segments[0]
        seg = sr.segment
        self.assertEqual([seg.frames[fs].bits >> 8 & 1 for fs in (60, 61, 62)], [0, 1, 0])
        self.assertEqual(joins.zone_deltas(seg, sr.replay.states, 8)[61], 336)
        edges = joins.edges(seg, joins.publishes(seg, sr.fit))
        ghosts = classify.ghosts(seg, edges, sr.replay.states)
        self.assertEqual([(g["class"], g["zone"], g["frame_seq"], g["peak"]) for g in ghosts],
                         [("G-MARGINAL", "B1", 61, 336)])


class MissWindowTests(unittest.TestCase):
    def test_misses_use_the_judge_window_of_the_note_type(self):
        """1 chart ms = 10,000 ticks = 1 ms of host time. Player 0 has judge
        timing +1.0 frame. The Touch table comes from chart.json, the Tap
        table from the built-in copy (param_table has no Tap row)."""
        freq = 10_000_000
        events = []

        def add(**fields):
            events.append(aq.make_event(order=len(events), **fields))

        # (index, class code, EJudgeType, button, TouchSensorType, appear ms)
        notes = [(0, 7, 3, 1, 0, 2000.0),     # TouchNoteB B2: Touch is judged to Appear+350
                 (1, 1, 0, 2, -1, 3000.0),    # TapNote A3: pressed before the window
                 (2, 10, 2, 4, -1, 4000.0),   # SlideRoot: no slide geometry
                 (3, 1, 0, 5, -1, 5000.0),    # TapNote A6: never touched
                 (4, 1, 0, 6, -1, 6000.0),    # TapNote A7: the game saw the push
                 (5, 1, 0, 7, -1, 7000.0)]    # TapNote A8: the push reached the game late
        for index, cls, judge_type, button, area, appear in notes:
            add(tick=int((appear + 500) * 10_000), kind=aq.NOTE_JUDGE, player=0, protocol=judge_type,
                a=index, b=cls, c=button, d=area, e=aq.TOO_LATE, f=-1, h=aq.i2f_bits(appear))
            add(tick=int((appear + 500) * 10_000) + 1, kind=aq.SCORE_RESULT, player=0, a=index, b=0,
                c=0, d=aq.TOO_LATE, e=3, flags=aq.SR_FIRST_WRITE)
        for ms, logical in ((6110.0, 6), (7250.0, 7)):
            add(tick=int(ms * 10_000), kind=aq.IN_GAME, player=0, mask3=1 << logical)
        touch = [aq.round_f32(f * classify.FRAME_MS + 50.0) for f in classify.JUDGE_FRAMES["Touch"]]
        chart = {"schema_version": 1, "judge": {"judge_adjust_ms": 50.0, "param_table": {"Touch": touch}},
                 "players": [{"player": 0, "judge_timing_frame": 1.0}]}
        game = aq.GameTrace(header={"frequency": freq}, events=events, chart=chart)
        for ev in events:
            game.by_kind.setdefault(ev.kind, []).append(ev)
        clock = aq.ChartClock(frequency=freq, pieces=[(0, 10 ** 12, 0, 0.0)])

        def edge(logical, ms):
            pub = joins.Publish(0, 1 << logical, 1, 0, 0, ms * 1_000_000, "frame")
            return joins.Edge(0, 0, logical, joins.ON, pub, pub, True)

        # 2360: inside Touch's window only with the +1 frame judge timing
        # (2000 + 16.7 + 350); 2800: in the 150 ms before Tap's window opens
        edges = {0: [edge(9, 2360.0), edge(2, 2800.0), edge(6, 6100.0), edge(7, 7210.0)]}
        rows = {r["note"]: r for r in classify.misses(game, clock, edges)}
        self.assertEqual({n: r["class"] for n, r in rows.items()},
                         {0: "M-TRANSPORT", 1: "M-EARLY", 2: "M-UNMAPPED", 3: "M-NO-TOUCH",
                          4: "M-TIMING", 5: "M-TIMING"})
        self.assertEqual(rows[0]["window_ms"], "1916.7..2366.7")
        self.assertEqual(rows[0]["window_source"], "chart")
        self.assertEqual(rows[1]["window_ms"], "2916.7..3216.7")
        self.assertEqual(rows[1]["window_source"], "built-in table")
        without_clock = {r["note"]: r["class"] for r in classify.misses(game, None, edges)}
        self.assertEqual(without_clock[0], "M-NO-CLOCK")
        self.assertEqual(without_clock[2], "M-UNMAPPED")


@unittest.skipIf(FW_TEST_REV, "synthetic captures model the working tree's firmware")
class SourceSelectionTests(unittest.TestCase):
    def test_algo_hash_finds_an_older_revision(self):
        log = subprocess.check_output(["git", "log", "--format=%H", "--", replay.CORE_PATH],
                                      cwd=ROOT, text=True).split()
        blobs = {}
        for commit in log:
            blob = subprocess.check_output(["git", "rev-parse", f"{commit}:{replay.CORE_PATH}"],
                                           cwd=ROOT, text=True).strip()
            blobs.setdefault(blob, commit)
        tree = subprocess.check_output(["git", "hash-object", replay.CORE_PATH], cwd=ROOT, text=True).strip()
        older = next((b for b in blobs if b != tree), None)
        if older is None:
            self.skipTest("capsense_core.c has a single revision")
        ident = {"id_flags": tio.ID_FLAG_ALGO_HASH | tio.ID_FLAG_DIRTY_KNOWN, "crc32": 1,
                 "algo_hash": int(older[:8], 16), "git_hash": "00000000"}
        src = replay.resolve_algo(ident)
        self.assertTrue(src.reliable, src.notes)
        blob = subprocess.run(["git", "hash-object", "--stdin"], input=src.core.encode(),
                              capture_output=True, cwd=ROOT).stdout.decode().strip()
        self.assertEqual(blob, older)
        missing = replay.resolve_algo(dict(ident, algo_hash=0x0BADF00D))
        self.assertFalse(missing.reliable)
        self.assertEqual(missing.label, "working tree")
        self.assertEqual(replay.resolve_algo(None, algo_rev="HEAD").rev, "HEAD")

    def test_git_hash_wins_when_its_core_is_the_recorded_blob(self):
        """A header-only commit (c578038 changed capsense_internal.h, not
        capsense_core.c) shares its core blob with an older commit; the build's
        own FW_GIT_HASH is the revision whose header goes with it."""
        def git(*args):
            return subprocess.check_output(["git", *args], cwd=ROOT, text=True).strip()

        for commit in git("log", "--format=%H", "--", replay.HEADER_PATH).split():
            blob = git("rev-parse", f"{commit}:{replay.CORE_PATH}")
            parent = subprocess.run(["git", "rev-parse", f"{commit}^:{replay.CORE_PATH}"], cwd=ROOT,
                                    capture_output=True, text=True).stdout.strip()
            if parent == blob:
                break
        else:
            self.skipTest("no header-only commit in this history")
        ident = {"id_flags": tio.ID_FLAG_ALGO_HASH | tio.ID_FLAG_DIRTY_KNOWN, "crc32": 1,
                 "algo_hash": int(blob[:8], 16), "git_hash": commit[:8]}
        src = replay.resolve_algo(ident)
        self.assertEqual(src.rev, commit)
        self.assertTrue(src.reliable)
        self.assertEqual(src.header, subprocess.check_output(
            ["git", "show", f"{commit}:{replay.HEADER_PATH}"], cwd=ROOT, text=True))
        self.assertNotEqual(replay._blob_hits(blob[:8])[0][0], commit)


def _aquamai_session(folder, truth):
    """An export folder per the AquaMai contract, built around a synthetic
    device capture: the device reports verbatim, a 60 fps FrameClock, the
    serial batches and TpLog the firmware bits would cause, and a few judged
    notes including a ghost opponent's score list."""
    freq = 10_000_000
    tick = lambda ns: ns // 100
    events, raw = [], bytearray()
    order = 0

    def add(**fields):
        nonlocal order
        events.append(aq.make_event(order=order, **fields))
        order += 1

    for host_ns, report in truth.records:
        kind = aq.DEV_REPORT if report[2] == 2 else aq.DEV_MODE1
        add(tick=tick(host_ns), kind=kind, player=0xFF, protocol=0, raw_offset=len(raw),
            raw_len=len(report), id=report[3])
        raw += report
    start = tick(truth.records[0][0])
    stop = tick(truth.records[-1][0])
    origin = start + 5_000_000                       # the note clock starts 0.5 s in
    gap = -1000.0
    frame = 0
    t = origin
    while t < stop:
        e = t - origin
        cur = aq.round_f32(aq.round_f32((e + 3) / freq * 1000.0) + aq.round_f32(gap))
        add(tick=t, mask0=e, kind=aq.FRAME_CLOCK, frame=frame, a=aq.i2f_bits(cur),
            b=aq.i2f_bits(cur - 16.6), c=aq.i2f_bits(gap), flags=0x07)
        frame += 1
        t += 166_667
    # serial batches: the firmware bits 2 ms after each FRAME_B arrival
    prev = None
    last_bits = 0
    for host_ns, report in truth.records:
        if report[2] == 2 and report[3] == tio.FRAME_B:
            bits = int.from_bytes(report[40:45], "little")
            if bits != prev:
                add(tick=tick(host_ns) + 20_000, kind=aq.SERIAL_BATCH, player=0, mask0=bits,
                    mask1=bits, id=1)
                prev = bits
            last_bits = bits
    # one tap judged Critical, one touch note missed, and the ghost's list 2
    add(tick=origin + 10_000_000, kind=aq.NOTE_JUDGE, frame=60, player=0, a=0, b=1, c=0, d=-1, e=7,
        f=-1, g=aq.i2f_bits(0.5), h=aq.i2f_bits(1000.0))
    add(tick=origin + 10_000_001, kind=aq.SCORE_RESULT, frame=60, player=0, a=0, b=0, c=7, d=7, e=3,
        flags=aq.SR_FIRST_WRITE)
    add(tick=origin + 20_000_000, kind=aq.NOTE_JUDGE, frame=120, player=0, protocol=3, a=1, b=7, c=1,
        d=0, e=14, f=-1, g=aq.i2f_bits(150.0), h=aq.i2f_bits(2000.0))
    add(tick=origin + 20_000_001, kind=aq.SCORE_RESULT, frame=120, player=0, a=1, b=4, c=14, d=14, e=3,
        flags=aq.SR_FIRST_WRITE)
    for index in range(2):
        add(tick=start + 10, kind=aq.SCORE_RESULT, frame=1, player=2, a=index, b=0, c=7, d=7, e=5,
            flags=aq.SR_FIRST_WRITE | aq.SR_GHOST)
    aq.write(folder, {"frequency": freq, "start_tick": start, "stop_tick": stop}, events, bytes(raw),
             chart={"schema_version": 1, "players": []},
             metadata={"schema_version": 1, "hooks": {"applied": 21, "expected": 21, "missing": [],
                                                      "failures": []}})
    return last_bits


@unittest.skipIf(FW_TEST_REV, "synthetic captures model the working tree's firmware")
class AquaMaiSessionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.tmp.cleanup)
        cls.truth = synth.generate(synth.Scenario(frames=900, config_at=None, loss_at=None))
        cls.folder = Path(cls.tmp.name) / "20260924-120000.000-s001-track1-music11451--1"
        _aquamai_session(cls.folder, cls.truth)
        cls.capture = tio.load(cls.folder)

    def test_loader_routes_device_reports_through_the_wire_decoder(self):
        cap = self.capture
        self.assertEqual(cap.origin, "aquamai")
        self.assertEqual(cap.problems, [])
        bench = sum(1 for _, r in self.truth.records if r[2] == 2)
        self.assertEqual(len(cap.reports[0]), bench)
        self.assertEqual(len(cap.mode1[0]), len(self.truth.records) - bench)
        self.assertEqual({e.kind for e in cap.game.events},
                         {aq.FRAME_CLOCK, aq.SERIAL_BATCH, aq.NOTE_JUDGE, aq.SCORE_RESULT})

    def test_session_validates_with_the_game_checks(self):
        v = val.validate(self.capture, detail=True)
        self.assertTrue(v.passed, [c.__dict__ for c in v.checks])
        names = {c.name: c for c in v.checks}
        self.assertEqual(names["frameclock"].status, val.PASS)
        self.assertEqual(names["hooks"].status, val.PASS)
        self.assertTrue(v.segments[0].replay.exact)
        clock = v.chart_clock
        self.assertEqual(len(clock.pieces), 1)
        first = self.capture.game.kind(aq.FRAME_CLOCK)[10]
        self.assertAlmostEqual(clock.chart_ms(first.tick), aq.f32(first.a), delta=0.01)

    def test_joins_exclude_the_ghost_and_find_the_board(self):
        game = self.capture.game
        notes = joins.j1_notes(game)
        self.assertEqual(sorted(notes), [(0, 0), (0, 1)])
        self.assertEqual(aq.real_players(game), [0])
        v = val.validate(self.capture, detail=True)
        analysis = report.analyze(self.capture, v)
        self.assertEqual(analysis.game["assignment"], {0: 0})
        j4 = analysis.game["j4"][0]
        joined = [j for j in j4 if j.edge is not None]
        self.assertGreater(len(joined), 0.9 * len(j4))
        # The helper derives each batch from its FRAME_B arrival + 2 ms, so the
        # latency is decision -> trace slot (longer behind a checkpoint) + 2 ms.
        latencies = [j.latency_us for j in joined]
        self.assertTrue(all(2000 < lat < 40_000 for lat in latencies), latencies)
        self.assertLess(clockfit.quantile(latencies, 0.5), 12_000)
        misses = analysis.game["misses"]
        self.assertEqual([(m["note"], m["zones"]) for m in misses], [(1, "B2")])
        with tempfile.TemporaryDirectory() as out:
            written = report.write(analysis, self.capture, out)
            self.assertIn("notes.csv", written)
            self.assertIn("misses.csv", written)


# --------------------------------------------------------------------------
# FRAME_P (compact_frame_and_sof_sync.md): one report per plain frame


def _record(frame_seq, raw, prev=None, **overrides):
    """A frame record (trace_io.RECORD_KEYS) that continues `prev` plainly."""
    rec = dict(frame_seq=frame_seq, raw=tuple(raw), rx_us=5_000_000, touch_bits=0, snapshot_seq=900,
               isr_frames=40, reset_epoch=1, stale_epoch=2, config_epoch=3, pub_epoch=4,
               lease_epoch=5, flags=0x81)
    if prev is not None:
        rec.update(rx_us=(prev["rx_us"] + 30_000) % tio.U32, snapshot_seq=prev["snapshot_seq"] + 2,
                   isr_frames=(prev["isr_frames"] + 1) & 0xFFFF,
                   **{k: prev[k] for k in ("reset_epoch", "stale_epoch", "config_epoch", "pub_epoch",
                                           "lease_epoch", "flags")})
    rec.update(overrides)
    return rec


def _two_reports(rec, trace_seq, send_us, game_path=0x04, boot_id=0xABCD1234):
    a = tio.encode_report(tio.FRAME_A, trace_seq, rec["frame_seq"], send_us, tio.body_frame_a(rec["raw"]))
    b = tio.encode_report(tio.FRAME_B, trace_seq + 1, rec["frame_seq"], send_us + 10, tio.body_frame_b(
        rec["raw"], rec["rx_us"], rec["touch_bits"], publish_delay_us=300,
        reset_epoch=rec["reset_epoch"], stale_epoch=rec["stale_epoch"], config_epoch=rec["config_epoch"],
        flags=rec["flags"], isr_frames=rec["isr_frames"], snapshot_seq=rec["snapshot_seq"],
        game_path=game_path, lease_epoch=rec["lease_epoch"], boot_id=boot_id,
        pub_epoch=rec["pub_epoch"], send_fn=0x2000))
    return [a, b]


def _prev_frame(rec, boot_id=0xABCD1234):
    """The Frame decode_frame_p chains to, as _assemble builds it from A+B."""
    wire = _two_reports(rec, 0, 7_000_000, boot_id=boot_id)
    a, b = (tio.decode_report(w) for w in wire)
    return tio._two_report_frame(a, b, b.send_us)


def _round_trip(rec, prev):
    choice = tio.frame_p_for(rec, prev)
    if choice is None:
        return None, None
    wire = tio.encode_frame_p(7, rec["frame_seq"], rec["touch_bits"], **choice)
    report = tio.decode_report(wire, host_ns=123)
    return choice, tio.decode_frame_p(report, _prev_frame(prev), game_path=0x04)


class FramePEncodingTests(unittest.TestCase):
    """The reference encoder (trace_io.frame_p_for, contract 1.1) against the
    decoder (contract 1.2), without the native replay."""

    def test_twelve_bit_packing_is_the_contract_layout(self):
        values = [0xABC, 0x123] + [0] * 30 + [0xFFF, 0x801]
        packed = tio.pack12(values)
        self.assertEqual(len(packed), 51)
        # b0 = f[2k] & 0xFF, b1 = f[2k] >> 8 | (f[2k+1] & 0x0F) << 4, b2 = f[2k+1] >> 4
        self.assertEqual(packed[:3], bytes([0xBC, 0x3A, 0x12]))
        self.assertEqual(packed[48:], bytes([0xFF, 0x1F, 0x80]))
        self.assertEqual(tio.unpack12(packed, 0), tuple(values))
        self.assertEqual((tio.sext12(0x800), tio.sext12(0x7FF), tio.sext12(0xFFF)), (-2048, 2047, -1))

    def test_abs12_round_trips_at_shift_0_and_4(self):
        prev = _record(99, [40000 + 3 * c for c in range(34)])
        for raw, shift in (([7 + 120 * c for c in range(34)], 0),         # odd values, all <= 4095
                           ([16 * (4095 - 100 * c) for c in range(34)], 4),   # up to 65520
                           ([64 * c for c in range(34)], 4)):              # ctz 6: shift stops at 4
            rec = _record(100, raw, prev, touch_bits=(1 << 33) | (1 << 5))
            choice, frame = _round_trip(rec, prev)
            self.assertEqual((choice["enc"], choice["shift"]), (tio.P_ABS12, shift), raw[:3])
            self.assertEqual(frame.raw, tuple(raw))
            self.assertEqual(frame.encoding, "ABS12")
            self.assertEqual(frame.bits, rec["touch_bits"])
        # an odd previous frame does not change the ABS12 shift
        odd_prev = _record(99, [1] * 34)
        choice, frame = _round_trip(_record(100, [8 * c for c in range(34)], odd_prev), odd_prev)
        self.assertEqual((choice["enc"], choice["shift"]), (tio.P_ABS12, 3))

    def test_delta12_signs_and_edges(self):
        base = [40001 + 7 * c for c in range(34)]                          # odd: shift 0, > 4095
        prev = _record(99, base)
        deltas = [-2048, 2047, -1, 1, 0, -300, 300] + [c - 13 for c in range(27)]
        rec = _record(100, [p + d for p, d in zip(base, deltas)], prev)
        choice, frame = _round_trip(rec, prev)
        self.assertEqual((choice["enc"], choice["shift"]), (tio.P_DELTA12, 0))
        self.assertEqual(frame.raw, rec["raw"])
        self.assertEqual(frame.encoding, "DELTA12")
        for bad in (-2049, 2048):
            over = _record(100, [base[0] + bad] + base[1:], prev)
            self.assertIsNone(tio.frame_p_encoding(over["raw"], prev["raw"]), bad)
            self.assertIsNone(tio.frame_p_for(over, prev), bad)
        # shift 3: the same range in units of 8 (values >= 32768, so no ABS12)
        base8 = [8 * (4200 + c) for c in range(34)]
        prev8 = _record(99, base8)
        edge = _record(100, [base8[0] - 2048 * 8, base8[1] + 2047 * 8] + base8[2:], prev8)
        choice, frame = _round_trip(edge, prev8)
        self.assertEqual((choice["enc"], choice["shift"]), (tio.P_DELTA12, 3))
        self.assertEqual(frame.raw, edge["raw"])
        self.assertIsNone(tio.frame_p_encoding([base8[0] + 2048 * 8] + base8[1:], base8))
        # DELTA12 at shift 4 never happens: values that are all multiples of
        # 16 always fit ABS12 at shift 4 (a 12-bit PSoC scan is always ABS12)
        self.assertEqual(tio.frame_p_encoding([65520] * 34, [0] * 34)[:2], (tio.P_ABS12, 4))

    def test_delta12_shift_comes_from_the_previous_frame_too(self):
        raw = [40000 + 4 * c for c in range(34)]                           # ctz 2, ABS12 does not fit
        for prev_raw, shift in (([40002 + 4 * c for c in range(34)], 1),   # ctz 1
                                ([40000 + 8 * c for c in range(34)], 2),   # ctz 3: raw decides
                                ([40001] + [40000] * 33, 0)):
            prev = _record(99, prev_raw)
            choice, frame = _round_trip(_record(100, raw, prev), prev)
            self.assertEqual((choice["enc"], choice["shift"]), (tio.P_DELTA12, shift), shift)
            self.assertEqual(frame.raw, tuple(raw))

    def test_frames_that_need_two_reports(self):
        prev = _record(99, [1000 + c for c in range(34)])
        raw = [1001 + c for c in range(34)]
        self.assertIsNotNone(tio.frame_p_for(_record(100, raw, prev), prev))
        for why, rec in (
                ("not the next frame", _record(101, raw, prev)),
                ("no previous record", None),
                ("CKPT_AFTER", _record(100, raw, prev, flags=0x81 | tio.FLAG_CKPT_AFTER)),
                ("SYNC", _record(100, raw, prev, flags=0x81 | tio.FLAG_SYNC)),
                ("RECORDS_LOST", _record(100, raw, prev, flags=0x81 | tio.FLAG_RECORDS_LOST)),
                ("SIM changed", _record(100, raw, prev, flags=0x01)),
                ("protocol changed", _record(100, raw, prev, flags=0x82)),
                ("pub_epoch", _record(100, raw, prev, pub_epoch=5)),
                ("stale_epoch", _record(100, raw, prev, stale_epoch=3)),
                ("isr skipped a frame", _record(100, raw, prev, isr_frames=42)),
                ("snapshot delta 0", _record(100, raw, prev, snapshot_seq=900)),
                ("snapshot delta 256", _record(100, raw, prev, snapshot_seq=900 + 256)),
                ("rx delta 65536", _record(100, raw, prev, rx_us=5_000_000 + 65536))):
            self.assertIsNone(tio.frame_p_for(rec, None if rec is None else prev), why)
        # the limits themselves still fit; isr_frames and rx_us wrap
        for rec in (_record(100, raw, prev, snapshot_seq=900 + 255),
                    _record(100, raw, prev, rx_us=5_000_000 + 65535)):
            self.assertIsNotNone(tio.frame_p_for(rec, prev))
        wrap_prev = _record(99, prev["raw"], isr_frames=0xFFFF, rx_us=tio.U32 - 100)
        wrapped = _record(100, raw, wrap_prev)
        self.assertEqual((wrapped["isr_frames"], wrapped["rx_us"]), (0, 29_900))
        choice, frame = _round_trip(wrapped, wrap_prev)
        self.assertEqual((choice["rx_delta"], frame.b["isr_frames"], frame.b["rx_us"]), (30_000, 0, 29_900))

    def test_reconstructed_record_has_the_frame_b_fields(self):
        prev = _record(0x1FF, [2000 + c for c in range(34)], snapshot_seq=tio.U32 - 1, flags=0x81)
        rec = _record(0x200, [2001 + c for c in range(34)], prev, touch_bits=(1 << 32) | 0x8000_0001)
        choice, frame = _round_trip(rec, prev)
        self.assertEqual(choice["snapshot_delta"], 2)
        wire = tio.encode_frame_p(9, rec["frame_seq"], rec["touch_bits"], **choice)
        self.assertEqual((wire[3] & 0x03, wire[5], wire[6]), (0x01, 0x00, 2))   # t32, frame_seq & 0xFF
        self.assertEqual(frame.frame_seq, 0x200)
        self.assertEqual(frame.b["snapshot_seq"], 1)                  # wraps modulo 2^32
        self.assertEqual(frame.bits, rec["touch_bits"])
        self.assertEqual(frame.b["isr_frames"], rec["isr_frames"])
        self.assertEqual(frame.epochs, (1, 2, 3))
        self.assertEqual((frame.b["pub_epoch"], frame.b["lease_epoch"], frame.b["boot_id16"]), (4, 5, 0x1234))
        self.assertEqual(frame.flags, 0x81)
        self.assertEqual(frame.b["game_path"], 0x04)
        # not on the wire
        self.assertEqual((frame.send_us, frame.b["send_fn"], frame.b["publish_delay_us"]), (None, None, None))

    def test_frame_p_is_dispatched_before_the_header_checks(self):
        prev = _record(99, [3000 + c for c in range(34)])
        rec = _record(100, [3001 + c for c in range(34)], prev, rx_us=prev["rx_us"] + 0x0101)
        wire = tio.encode_frame_p(3, 100, 0, **tio.frame_p_for(rec, prev))
        self.assertNotEqual(wire[5:8], bytes([0, tio.TRACE_FORMAT, 0]))   # would fail the old header rule
        report = tio.decode_report(wire)
        self.assertEqual((report.kind, report.kind_name, report.trace_seq), (tio.FRAME_P, "FRAME_P", 3))
        self.assertEqual((report.frame_seq, report.send_us, report.trace_format), (None, None, None))
        self.assertEqual(report.fields["frame_seq_lo"], 100)
        for bad_kind in (0x80 | 5 << 3, 0x80 | 7 << 3, 0x80 | 0x04):     # shift 5..7, reserved bit 2
            bad = bytearray(wire)
            bad[3] = bad_kind
            with self.assertRaises(tio.TraceFormatError):
                tio.decode_report(bytes(bad))
        cap = tio.Capture(origin="bench", path="p", header={})
        cap.add_report(bytes(bad), 1)
        self.assertEqual((len(cap.problems), cap.unsupported), (1, {}))

    def test_status_bytes_60_to_63(self):
        wire = tio.encode_report(tio.STATUS, 0, 1, 2, tio.body_status(
            game_path=0x2C, sof_synced=1, sync_position=2, missed_collections=0xBEEF))
        f = tio.decode_report(wire).fields
        self.assertEqual((f["game_path"], f["sof_synced"], f["sync_position"], f["missed_collections"]),
                         (0x2C, 1, 2, 0xBEEF))
        self.assertEqual((wire[60], wire[61], wire[62], wire[63]), (0x2C, 0x05, 0xEF, 0xBE))
        self.assertEqual(tio.SYNC_POSITION_US[f["sync_position"]], 467)
        old = tio.decode_report(tio.encode_report(tio.STATUS, 0, 1, 2, tio.body_status())).fields
        self.assertEqual((old["game_path"], old["sof_synced"], old["missed_collections"]), (0, 0, 0))


def _records(count, first_fs=200, period_us=30_000):
    """Frame records that all fit FRAME_P after the first (ABS12)."""
    records, prev = [], None
    for k in range(count):
        raw = [2000 + ((k * 37 + c * 11) % 900) for c in range(34)]
        rec = _record(first_fs + k, raw, prev, touch_bits=(k & 3) << 32 | k)
        if prev is not None:
            rec["rx_us"] = (prev["rx_us"] + period_us) % tio.U32
        records.append(rec)
        prev = rec
    return records


def _sequence(records, period_us=30_000, before=None):
    """The reports a leased firmware sends for `records`, by the reference
    encoder: a STATUS, then per frame FRAME_P where contract 1.1 allows it,
    else FRAME_A + FRAME_B. before: {frame_seq: [report]} sent right before
    that frame. trace_seq runs without gaps. Returns [(host_ns, report,
    frame_seq or None)]."""
    before = before or {}
    out = []
    send = 7_000_000

    def emit(host, report, fs):
        report = bytearray(report)
        report[4] = len(out) & 0xFF
        out.append((host, bytes(report), fs))

    emit(9_000_000_000, tio.encode_report(tio.STATUS, 0, records[0]["frame_seq"] - 1, send,
                                          tio.body_status(boot_id=0xABCD1234, uptime_ms=send // 1000,
                                                          game_path=0x04)), None)
    for k, rec in enumerate(records):
        host = 10_000_000_000 + k * period_us * 1000
        for n, report in enumerate(before.get(rec["frame_seq"], ())):
            emit(host - 100_000 + n, report, None)
        choice = tio.frame_p_for(rec, records[k - 1]) if k else None
        if choice is None:
            for n, report in enumerate(_two_reports(rec, 0, send + k * period_us)):
                emit(host + n * 1_000_000, report, rec["frame_seq"])
        else:
            emit(host, tio.encode_frame_p(0, rec["frame_seq"], rec["touch_bits"], **choice),
                 rec["frame_seq"])
    return out


def _capture_from(entries):
    cap = tio.Capture(origin="bench", path="sequence", header={})
    for host_ns, report, _ in entries:
        cap.add_report(report, host_ns)
    return cap


def _load_monitor():
    spec = importlib.util.spec_from_file_location("touch_hid_monitor",
                                                  ROOT / "scripts" / "touch_hid_monitor.py")
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
    except (ImportError, ValueError) as exc:     # ctypes.wintypes off Windows
        raise unittest.SkipTest(f"touch_hid_monitor.py does not import here: {exc}")
    return module


class FramePChainTests(unittest.TestCase):
    """Chaining rules of contract 1.2 on hand-built sequences."""

    def test_sequence_decodes_exactly(self):
        records = _records(12)
        seg = tio.segments(_capture_from(_sequence(records)))[0]
        self.assertEqual(sorted(seg.frames), [r["frame_seq"] for r in records])
        self.assertEqual(tio.frame_encodings(seg),
                         {tio.TWO_REPORT: 1, "ABS12": 11, "DELTA12": 0, "P_undecodable": 0})
        for rec in records:
            f = seg.frames[rec["frame_seq"]]
            self.assertEqual((f.raw, f.bits, f.b["snapshot_seq"], f.b["rx_us"], f.b["isr_frames"]),
                             (rec["raw"], rec["touch_bits"], rec["snapshot_seq"], rec["rx_us"],
                              rec["isr_frames"]))

    def test_a_lost_record_breaks_the_chain_until_the_next_two_report_frame(self):
        records = _records(12)
        records[8]["flags"] |= tio.FLAG_CKPT_AFTER          # frame 208: FRAME_A + FRAME_B
        entries = _sequence(records)
        lost = [e for e in entries if e[2] != 204]
        seg = tio.segments(_capture_from(lost))[0]
        self.assertEqual(sorted(seg.frames), [200, 201, 202, 203, 208, 209, 210, 211])
        self.assertEqual(seg.p_undecodable, {"chain": 3})                 # 205, 206, 207
        self.assertEqual(tio.frame_encodings(seg)["P_undecodable"], 3)
        for fs in sorted(seg.frames):
            self.assertEqual(seg.frames[fs].raw, records[fs - 200]["raw"], fs)
        v = val.validate(_capture_from(lost))
        transport = next(c for c in v.checks if c.name == "transport")
        self.assertEqual(transport.status, val.WARN)
        self.assertIn("FRAME_P not decodable 3 (chain 3)", transport.detail)
        t = v.segments[0].transport
        self.assertEqual((t["trace_seq_missing"], t["frames_not_recorded_in_span"]), (1, 4))
        # A lost FRAME_B: its FRAME_A alone is no record to continue.
        records[4]["flags"] |= tio.FLAG_CKPT_AFTER          # frame 204: FRAME_A + FRAME_B
        entries = _sequence(records)
        no_b = [e for e in entries if not (e[2] == 204 and e[1][3] == tio.FRAME_B)]
        seg = tio.segments(_capture_from(no_b))[0]
        self.assertEqual(sorted(seg.frames), [200, 201, 202, 203, 208, 209, 210, 211])
        self.assertEqual((seg.p_undecodable, seg.orphans), ({"chain": 3}, {"FRAME_A": 1}))

    def test_game_path_comes_from_the_latest_frame_b_or_status(self):
        records = _records(8)
        status = tio.encode_report(tio.STATUS, 0, 203, 7_500_000, tio.body_status(
            boot_id=0xABCD1234, uptime_ms=7_500, game_path=0x0D))
        entries = _sequence(records, before={204: [status]})
        seg = tio.segments(_capture_from(entries))[0]
        self.assertEqual([seg.frames[fs].b["game_path"] for fs in range(200, 208)],
                         [0x04] * 4 + [0x0D] * 4)
        self.assertEqual(seg.statuses[-1].fields["game_path"], 0x0D)
        # A lost report may have been a STATUS with a new value: unknown until
        # the next FRAME_B or STATUS, while the frames still decode.
        lost = [e for e in entries if e[1][3] != tio.STATUS or e[1][60] != 0x0D]
        self.assertEqual(len(lost), len(entries) - 1)
        seg = tio.segments(_capture_from(lost))[0]
        self.assertEqual(sorted(seg.frames), list(range(200, 208)))
        self.assertEqual([seg.frames[fs].b["game_path"] for fs in range(200, 208)],
                         [0x04] * 4 + [None] * 4)
        health = classify.link_health(seg, val.transport(seg))
        self.assertEqual(health["game_path_frames"], {"heartbeat": 4, "unknown": 4})

    def test_a_low_byte_that_aliases_after_256_lost_frames_is_not_decoded(self):
        """256 FRAME_P lost and one STATUS: the trace_seq gap shows 1 report,
        and frame 457 carries the low byte the chain expects of 201."""
        records = _records(262, period_us=20_000)
        extra = tio.encode_report(tio.STATUS, 0, 300, 9_000_000, tio.body_status(boot_id=0xABCD1234))
        entries = _sequence(records, period_us=20_000, before={301: [extra]})
        kept = [e for e in entries if not ((e[2] is not None and 200 < e[2] <= 456)
                                           or e[1][3] == tio.STATUS and e[0] > 9_000_000_000)]
        self.assertEqual(len(entries) - len(kept), 257)
        seg = tio.segments(_capture_from(kept))[0]
        self.assertEqual(tio.trace_seq_gaps(seg.reports), 1)
        self.assertEqual(seg.reports[3].fields["frame_seq_lo"], 201 & 0xFF)
        self.assertEqual(sorted(seg.frames), [200])
        self.assertEqual(seg.p_undecodable, {"alias_guard": 1, "chain": 4})

    def test_clock_fit_leaves_frame_p_out(self):
        """FRAME_P has no send_us: its arrival must not reach the fit. Moving
        every FRAME_P 10 s earlier (it would drag the lower envelope) changes
        nothing."""
        records = _records(300)
        entries = _sequence(records)
        seg = tio.segments(_capture_from(entries))[0]
        samples, fns = clockfit.segment_samples(seg)
        carriers = [r for r in seg.reports if r.kind != tio.FRAME_P]
        self.assertEqual(len(samples), len(carriers))
        self.assertLess(len(carriers), 10)
        self.assertEqual(len(fns), 1)                       # frame 200's FRAME_B only
        early = [(h - 10_000_000_000 if r[3] & tio.FRAME_P else h, r, fs) for h, r, fs in entries]
        self.assertEqual(clockfit.segment_samples(tio.segments(_capture_from(early))[0]), (samples, fns))
        self.assertTrue(all(s is None for s, r in zip(seg.send_us, seg.reports) if r.kind == tio.FRAME_P))


class MonitorSummaryFramePTests(unittest.TestCase):
    """scripts/touch_hid_monitor.py's live summary on FRAME_P (no device)."""

    @classmethod
    def setUpClass(cls):
        cls.monitor = _load_monitor()

    def summary(self, entries):
        summary = self.monitor.TraceSummary()
        for _, report, _ in entries:
            summary.feed(report)
        return summary

    def test_no_false_gaps_and_encodings_counted(self):
        records = _records(40)
        records[20]["flags"] |= tio.FLAG_CFG_PRECEDES        # one FRAME_A + FRAME_B in between
        summary = self.summary(_sequence(records))
        self.assertEqual((summary.trace_seq_gaps, summary.frame_gaps, summary.p_undecodable), (0, 0, 0))
        self.assertEqual(dict(summary.records), {"two_report": 2, "ABS12": 38})
        self.assertEqual(summary.frame_seq, 239)
        line = summary.line()
        self.assertIn("FRAME_P=38", line)
        self.assertIn("records two_report=2 ABS12=38 DELTA12=0 p_undecodable=0", line)
        self.assertIn('"game_path": 4', line)

    def test_a_lost_record_is_one_gap_and_undecodable_frames(self):
        records = _records(40)
        records[20]["flags"] |= tio.FLAG_CFG_PRECEDES
        summary = self.summary([e for e in _sequence(records) if e[2] != 210])
        self.assertEqual((summary.trace_seq_gaps, summary.frame_gaps), (1, 1))
        self.assertEqual(summary.p_undecodable, 9)            # 211..219, until 220's FRAME_A + FRAME_B
        self.assertEqual(summary.frame_seq, 239)


@unittest.skipIf(FW_TEST_REV, "synthetic captures model the working tree's firmware")
class FramePCaptureTests(unittest.TestCase):
    """A synthetic capture whose producer writes FRAME_P where contract 1.1
    allows it: low idle raw values give ABS12, presses DELTA12, onsets, sync
    points, checkpoints and CFG frames FRAME_A + FRAME_B. Two game_path
    changes arrive between FRAME_P frames, so only STATUS can carry them."""

    @classmethod
    def setUpClass(cls):
        cls.engine = working_engine()
        cls.scenario = synth.Scenario(frame_p=True, base_range=(1000, 3000),
                                      game_path_changes={300: 0x05, 700: 0x0C})
        cls.truth = synth.generate(cls.scenario, cls.engine)
        cls.boot = cls.truth.boots[0]
        cls.capture = _capture(cls.truth)
        cls.validation = val.validate(cls.capture, detail=True)
        cls.seg = cls.validation.segments[0].segment

    def test_mixed_trace_decodes_to_exactly_the_encoded_frames(self):
        seg, boot = self.seg, self.boot
        self.assertEqual(self.capture.problems, [])
        self.assertEqual(sorted(seg.frames), [i + 1 for i in boot.recorded])
        counts = collections.Counter(boot.encodings.values())
        self.assertTrue(all(counts[k] > 100 for k in (tio.TWO_REPORT, "ABS12", "DELTA12")), counts)
        self.assertEqual(tio.frame_encodings(seg), {**counts, "P_undecodable": 0})
        for i in boot.recorded:
            f, rec = seg.frames[i + 1], boot.records[i]
            self.assertEqual(f.encoding, boot.encodings[i], i)
            self.assertEqual((f.raw, f.bits, f.b["snapshot_seq"], f.b["rx_us"]),
                             (rec["raw"], rec["touch_bits"], rec["snapshot_seq"], rec["rx_us"]), i)
            self.assertEqual((f.b["isr_frames"], f.epochs, f.b["pub_epoch"], f.flags & 0x83),
                             (rec["isr_frames"], (rec["reset_epoch"], rec["stale_epoch"],
                                                  rec["config_epoch"]), rec["pub_epoch"],
                              rec["flags"] & 0x83), i)
        self.assertEqual(seg.orphans, {})
        self.assertEqual(tio.trace_seq_gaps(seg.reports), 0)

    def test_replay_and_joins_work_unchanged(self):
        v = self.validation
        self.assertTrue(v.passed, [c.__dict__ for c in v.checks])
        rep = v.segments[0].replay
        self.assertTrue(rep.exact)
        self.assertEqual(rep.ops, {"R": 1, "S": 1, "C": 1})
        self.assertEqual(rep.unsynced_frames, 0)
        for fs, bits in rep.bits.items():
            self.assertEqual(bits, self.boot.bits[fs - 1], fs)
        analysis = report.analyze(self.capture, v)
        sa = analysis.segments[0]
        self.assertGreater(sa.mode1.matched, 5000)
        self.assertEqual(sa.mode1.mismatched, [])
        self.assertEqual(sorted(p.kind for p in sa.pubs if p.kind != "frame"), ["reset", "stale"])
        estimated = [p for p in sa.pubs if p.estimated]
        self.assertEqual(len(estimated), sum(1 for e in self.boot.encodings.values() if e != tio.TWO_REPORT))
        self.assertTrue(all(p.frame.encoding != tio.TWO_REPORT for p in estimated))
        self.assertEqual(sa.health["transport"]["frame_encodings"]["P_undecodable"], 0)

    def test_game_path_changes_reach_frame_p_through_status(self):
        seg, boot = self.seg, self.boot
        for i in boot.recorded:
            self.assertEqual(seg.frames[i + 1].b["game_path"], boot.game_path[i], i)
        # frames whose value changed since the previous frame record, and both
        # are FRAME_P: only a STATUS in between can have told the decoder
        switched = [i for i in boot.recorded if i - 1 in boot.game_path
                    and boot.game_path[i] != boot.game_path[i - 1]
                    and boot.encodings[i] != tio.TWO_REPORT]
        self.assertGreaterEqual(len(switched), 1)
        self.assertEqual({s.fields["game_path"] for s in seg.statuses}, {0x04, 0x05, 0x0C})

    def test_clock_fit_uses_only_reports_with_send_us(self):
        seg = self.seg
        samples, fns = clockfit.segment_samples(seg)
        p_reports = sum(1 for r in seg.reports if r.kind == tio.FRAME_P)
        self.assertGreater(p_reports, 500)
        self.assertEqual(len(samples), len(seg.reports) - p_reports)
        self.assertEqual(len(fns), sum(1 for e in self.boot.encodings.values() if e == tio.TWO_REPORT))
        fit = self.validation.segments[0].fit
        self.assertLess(abs(fit.drift_ppm - self.scenario.drift_ppm), 5)
        self.assertLess(fit.residual_us["p1"], 100)
        self.assertLess(abs(fit.sof["diff_ppm"]), 60)

    def test_monitor_summary_has_no_false_gaps(self):
        summary = _load_monitor().TraceSummary()
        for _, report_bytes in self.truth.records:
            summary.feed(report_bytes)
        counts = collections.Counter(self.boot.encodings.values())
        self.assertEqual((summary.trace_seq_gaps, summary.frame_gaps, summary.p_undecodable), (0, 0, 0))
        self.assertEqual(dict(summary.records), dict(counts))

    def test_a_lost_frame_p_is_reported_not_decoded_wrong(self):
        """Drop the report of a DELTA12 frame followed by more FRAME_P: those
        are undecodable until the next FRAME_A + FRAME_B, and everything that
        does decode is still the truth."""
        boot = self.boot
        rec = boot.recorded
        pos = next(k for k in range(len(rec) - 3)
                   if rec[k + 3] == rec[k] + 3 and boot.encodings[rec[k]] == "DELTA12"
                   and all(boot.encodings[rec[k + j]] != tio.TWO_REPORT for j in (1, 2, 3)))
        lost = rec[pos]                                   # frame index; frame_seq lost + 1
        resume = next(i for i in rec[pos + 1:] if boot.encodings[i] == tio.TWO_REPORT)
        undecodable = [i for i in rec[pos + 1:] if i < resume]
        drop = self._arrival_of(lost + 1)
        records = [(h, r) for h, r in self.truth.records if h != drop]
        self.assertEqual(len(records), len(self.truth.records) - 1)
        cap = tio.Capture(origin="bench", path="lossy", header={})
        for h, r in records:
            cap.add_report(r, h)
        seg = tio.segments(cap)[0]
        self.assertEqual(seg.p_undecodable, {"chain": len(undecodable)})
        missing = {lost} | set(undecodable)
        self.assertEqual(sorted(seg.frames), [i + 1 for i in rec if i not in missing])
        for fs, f in seg.frames.items():
            self.assertEqual((f.raw, f.bits), (boot.records[fs - 1]["raw"], boot.records[fs - 1]["touch_bits"]))
        v = val.validate(cap)
        self.assertTrue(v.passed)                          # a WARN, and the rest still replays
        self.assertTrue(v.segments[0].replay.exact)
        self.assertIn(f"FRAME_P not decodable {len(undecodable)}",
                      next(c.detail for c in v.checks if c.name == "transport"))
        summary = _load_monitor().TraceSummary()
        for _, r in records:
            summary.feed(r)
        self.assertEqual((summary.trace_seq_gaps, summary.frame_gaps, summary.p_undecodable),
                         (1, 1, len(undecodable)))

    def _arrival_of(self, frame_seq):
        """Host time of the FRAME_P of frame_seq in the truth records."""
        current = None
        for h, r in self.truth.records:
            if r[2] != 2:
                continue
            if r[3] == tio.FRAME_B:
                current = int.from_bytes(r[8:12], "little")
            elif r[3] & tio.FRAME_P and current is not None:
                current += 1
                if current == frame_seq:
                    return h
        raise AssertionError(frame_seq)

    def test_aquamai_session_with_frame_p(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "session"
            _aquamai_session(folder, self.truth)
            cap = tio.load(folder)
        seg = tio.segments(cap)[0]
        self.assertEqual(sorted(seg.frames), [i + 1 for i in self.boot.recorded])
        self.assertEqual(seg.p_undecodable, {})


class FormatOneTests(unittest.TestCase):
    def test_format_1_status_has_no_game_path_or_sync_fields(self):
        """Firmware before FRAME_P sends trace_format 1 with STATUS 60..63
        zero: those read as unknown, the rest as before."""
        body = tio.body_status(game_path=0x04, sof_synced=1, missed_collections=7)
        old = bytearray(tio.encode_report(tio.STATUS, 0, 1, 2, body))
        old[6] = 1
        rep = tio.decode_report(bytes(old))
        for name in tio.STATUS_FORMAT2_FIELDS:
            self.assertNotIn(name, rep.fields)
        self.assertIn("boot_id", rep.fields)
        rep2 = tio.decode_report(tio.encode_report(tio.STATUS, 0, 1, 2, body))
        self.assertEqual((rep2.trace_format, rep2.fields["game_path"], rep2.fields["sof_synced"],
                          rep2.fields["missed_collections"]), (2, 0x04, 1, 7))

    @unittest.skipIf(FW_TEST_REV, "synthetic captures model the working tree's firmware")
    def test_a_format_1_capture_still_validates(self):
        """A bench capture of the first trace firmware: every report in format
        1, STATUS without 60..63. It assembles and replays as before, the game
        path coming from FRAME_B alone."""
        truth = synth.generate(synth.Scenario(frames=400, second_boot_frames=0), working_engine())
        records = []
        for host_ns, report in truth.records:
            report = bytearray(report)
            if tio.report_mode(report) == tio.MODE_TRACE and not report[3] & tio.FRAME_P:
                report[6] = 1
                if report[3] == tio.STATUS:
                    report[60:64] = bytes(4)
            records.append((host_ns, bytes(report)))
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "format1.mtrc.gz"
            tio.write_bench_capture(path, truth.header, records)
            capture = tio.read_bench_capture(path)
        v = val.validate(capture)
        replay = [c for c in v.checks if c.name == "replay"]
        self.assertTrue(replay and all(c.status == val.PASS for c in replay), v.checks)
        statuses = [r for boot in capture.reports.values() for r in boot if r.kind == tio.STATUS]
        self.assertTrue(statuses)
        self.assertTrue(all("game_path" not in r.fields for r in statuses))


if __name__ == "__main__":
    unittest.main()
