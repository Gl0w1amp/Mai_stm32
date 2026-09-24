"""The offline touch-trace tool (tools/touch_trace) end to end, no hardware.

Synthetic captures are made the way the firmware would make them
(tools/touch_trace/synth.py: the real decision via the native replay, the
spec's producer rules, every report encoded per the wire-format contract),
then decoded, split into boots, replayed and clock-fitted, and must come out
exact against the generator's truth. The AquaMai loader is exercised with a
session folder written per the export contract.
"""
import gzip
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
        """trace_format 2 would be decoded with format-1 offsets and no
        message: it fails validation instead. So do a bench file or an AquaMai
        export of another version."""
        newer = bytearray(tio.encode_report(tio.STATUS, 0, 1, 2, tio.body_status()))
        newer[6] = 2
        with self.assertRaises(tio.UnsupportedFormatError):
            tio.decode_report(bytes(newer))
        cap = tio.Capture(origin="bench", path="t", header={})
        cap.add_report(bytes(newer), 1)
        cap.add_report(tio.encode_report(tio.STATUS, 1, 1, 3, tio.body_status()), 2)
        self.assertEqual(cap.unsupported, {"trace_format 2 (this tool reads 1)": 1})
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


if __name__ == "__main__":
    unittest.main()
