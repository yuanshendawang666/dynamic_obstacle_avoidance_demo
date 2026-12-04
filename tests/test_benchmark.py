"""Batch orchestration tests use a fake subprocess, never synthetic physical results."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

from benchmark_metrics import aggregate, normalize, save_json, summarize
from benchmark_static import SOURCE_FILES, execute, parse_args, run_suite
from robot import ContactEpisodes


def report(success=True):
    return dict(success=success, phase="DONE" if success else "FAILED",
                failure=None if success else "timeout", traveled_m=6., sim_seconds=80.,
                wall_seconds=40., goal_error_m=.1 if success else 2.,
                slam_position_rmse_m=.03, odometry_position_rmse_m=.08,
                robot_environment_contact_steps=0, robot_environment_collision_events=0,
                events=[dict(phase="RECOVER_CLEARANCE"), dict(phase="NAVIGATE"),
                        dict(phase="RECOVER_CLEARANCE")])


class MetricsTests(unittest.TestCase):
    def test_failure_denominator_and_success_only_time(self):
        good = normalize(report(), 0, "completed")
        bad_report = report(False)
        bad_report["sim_seconds"] = 120.
        bad_report["traveled_m"] = 2.
        bad = normalize(bad_report, 1, "completed")
        s = aggregate([good, bad], 3)
        self.assertEqual(s["success_rate"], .5)
        self.assertEqual(s["pending"], 1)
        self.assertEqual(s["successful_attempts"]["sim_seconds"]["mean"], 80.)
        self.assertEqual(s["all_attempts"]["sim_seconds"]["mean"], 100.)
        self.assertEqual(s["all_attempts"]["recovery_events"]["mean"], 2.)

    def test_missing_report_is_not_zero_measurement(self):
        row = normalize({}, 2, "missing_report")
        s = aggregate([row], 1)
        self.assertFalse(row["success"])
        self.assertIsNone(row["collision_events"])
        self.assertEqual(s["all_attempts"]["slam_rmse_m"]["n"], 0)
        self.assertIsNone(s["collision_events_sum"])

    def test_invalid_claim_cannot_pass(self):
        for key, value in [("goal_error_m", .26), ("robot_environment_contact_steps", 1),
                           ("phase", "FAILED"), ("traveled_m", float("nan"))]:
            r = report()
            r[key] = value
            self.assertFalse(normalize(r, 0, "completed")["success"])
        self.assertFalse(normalize(report(), 1, "completed")["success"])
        self.assertFalse(normalize(report(), 0, "wall_timeout")["success"])

    def test_contact_episodes(self):
        counter = ContactEpisodes()
        for touching in [False, True, True, False, True, False]:
            counter.update(touching)
        self.assertEqual(counter.events, 2)

    def test_single_sample_std_is_missing(self):
        s = aggregate([normalize(report(), 0, "completed")], 1)
        self.assertIsNone(s["all_attempts"]["path_m"]["std"])


class RunnerTests(unittest.TestCase):
    def fixture(self, base):
        project = base/"project"
        project.mkdir()
        for name in SOURCE_FILES:
            (project/name).write_text("# test fixture\n", encoding="utf-8")
        # One success, one normal task failure, one process crash with no report.
        source = '''import argparse, json
from pathlib import Path
p=argparse.ArgumentParser()
p.add_argument("--output")
p.add_argument("--seed",type=int)
a,_=p.parse_known_args()
out=Path(a.output); out.mkdir(parents=True)
if a.seed==42: raise SystemExit(9)
r=REPORT
r["success"]=a.seed==7
r["phase"]="DONE" if r["success"] else "FAILED"
r["failure"]=None if r["success"] else "timeout"
(out/"mission.json").write_text(json.dumps(r))
raise SystemExit(0 if r["success"] else 1)
'''.replace("REPORT", repr(report()))
        (project/"run_demo.py").write_text(source, encoding="utf-8")
        return project

    def test_suite_resume_and_source_guard(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            project = self.fixture(base)
            output = base/"output"
            arguments = ["--output", str(output), "--cases", "center", "--skip-preflight"]
            self.assertEqual(run_suite(parse_args(arguments), project), 1)
            s = json.loads((output/"summary.json").read_text(encoding="utf-8"))["overall"]
            self.assertEqual(s["attempted"], 3)
            self.assertEqual(s["successes"], 1)
            self.assertAlmostEqual(s["success_rate"], 1/3)
            self.assertEqual(s["all_attempts"]["path_m"]["n"], 2)
            before = sorted(str(p.relative_to(output)) for p in output.rglob("attempt_*"))
            self.assertEqual(run_suite(parse_args(arguments+["--resume"]), project), 1)
            self.assertEqual(before, sorted(str(p.relative_to(output)) for p in output.rglob("attempt_*")))
            (project/"scene.py").write_text("# changed\n")
            with self.assertRaises(ValueError):
                run_suite(parse_args(arguments+["--resume"]), project)

    def test_preflight_failure_does_not_create_trial_failures(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            project = self.fixture(base)
            (project/"check_env.py").write_text("raise SystemExit(2)\n")
            output=base/"output"
            self.assertEqual(run_suite(parse_args(["--output",str(output),"--cases","empty"]),project),2)
            result=summarize(output)
            self.assertEqual(result["attempted"],0)
            self.assertEqual(result["pending"],3)

    def test_timeout_reaps_process(self):
        with tempfile.TemporaryDirectory() as directory:
            status, code, elapsed = execute([sys.executable,"-c","import time; time.sleep(30)"],
                                           Path(directory)/"log", .1, directory)
            self.assertEqual(status,"wall_timeout")
            self.assertIsNotNone(code)
            self.assertLess(elapsed,10)

    def test_duplicate_seed_rejected(self):
        with self.assertRaises(SystemExit):
            parse_args(["--seeds","7","7"])

    def test_partial_summary_lists_pending_cases(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            from benchmark_metrics import CASES
            save_json(root/"protocol.json",dict(cases=CASES,seeds=[7,19,42]))
            s=summarize(root)
            self.assertEqual(s["pending"],18)
            self.assertIsNone(s["success_rate"])
            self.assertIn("待运行 18 次",(root/"summary.md").read_text(encoding="utf-8"))


if __name__=="__main__":
    unittest.main()
