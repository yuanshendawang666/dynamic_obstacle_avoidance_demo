"""Run a reproducible static-obstacle suite sequentially, without video rendering."""
import argparse
from datetime import datetime, timezone
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from benchmark_metrics import CASES, normalize, save_json, summarize

SOURCE_FILES = ("benchmark_static.py", "benchmark_metrics.py", "run_demo.py", "check_env.py",
                "robot.py", "navigation.py", "slam.py", "scene.py")


def execute(command, log, timeout, cwd):
    """Always reap a child, including on Ctrl+C and timeout."""
    started = time.monotonic()
    with Path(log).open("w", encoding="utf-8") as stream:
        child = subprocess.Popen(command, cwd=cwd, stdout=stream, stderr=subprocess.STDOUT)
        try:
            code = child.wait(timeout=timeout)
            status = "completed"
        except (subprocess.TimeoutExpired, KeyboardInterrupt) as exc:
            status = "interrupted" if isinstance(exc, KeyboardInterrupt) else "wall_timeout"
            child.terminate()
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
            code = child.returncode
    return status, code, round(time.monotonic()-started, 3)


def protocol_for(args, project):
    versions = {}
    for name in ("numpy", "scipy", "mujoco", "torch", "opencv-python"):
        try:
            versions[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            versions[name] = None
    return dict(schema_version=1, cases=[c for c in CASES if c["id"] in args.cases],
                seeds=args.seeds, speed=args.speed, clearance=args.clearance,
                max_seconds=args.max_seconds, wall_timeout=args.wall_timeout,
                a1=str(Path(args.a1).expanduser().resolve()) if args.a1 else os.getenv("A1_XML"),
                policy=str(Path(args.policy).expanduser().resolve()) if args.policy else os.getenv("A1_POLICY"),
                sources={f: hashlib.sha256((project/f).read_bytes()).hexdigest() for f in SOURCE_FILES},
                python=sys.version, versions=versions)


def run_suite(args, project=None):
    project = Path(project or Path(__file__).resolve().parent)
    root = args.output.expanduser().resolve()
    if args.summarize_only:
        print(json.dumps(summarize(root), ensure_ascii=False, indent=2))
        return 0
    desired = protocol_for(args, project)
    if args.list:
        print(json.dumps(desired, ensure_ascii=False, indent=2))
        print(f"Total: {len(desired['cases'])*len(desired['seeds'])} trials; no simulation started.")
        return 0
    if (root/"protocol.json").exists() and args.resume:
        previous = json.loads((root/"protocol.json").read_text(encoding="utf-8"))
        if {k: v for k, v in previous.items() if k != "created_utc"} != desired:
            raise ValueError("Resume requires identical code, environment, cases, seeds and parameters.")
        protocol = previous
    else:
        if root.exists() and any(root.iterdir()):
            raise ValueError("Output is not empty. Use --resume with the original parameters, or a new output.")
        root.mkdir(parents=True, exist_ok=True)
        protocol = dict(desired, created_utc=datetime.now(timezone.utc).isoformat())
        save_json(root/"protocol.json", protocol)
    summarize(root)
    # A real environment probe prevents missing assets/dependencies from being
    # confused with navigation failures across all 18 trials.
    if not args.skip_preflight:
        command = [sys.executable, "-u", str(project/"check_env.py"), "--skip-render"]
        for flag in ("a1", "policy"):
            if protocol[flag]:
                command += ["--"+flag, protocol[flag]]
        status, code, elapsed = execute(command, root/"preflight.log", args.wall_timeout, project)
        save_json(root/"preflight.json", dict(status=status, returncode=code, wall_seconds=elapsed))
        if status != "completed" or code != 0:
            print(f"Preflight failed; no new trial started. See {root/'preflight.log'}")
            return 2
    total = len(protocol["cases"])*len(protocol["seeds"])
    index = 0
    for case in protocol["cases"]:
        for seed in protocol["seeds"]:
            index += 1
            directory = root/"runs"/case["id"]/f"seed_{seed}"
            receipt = directory/"result.json"
            if receipt.exists():
                print(f"[{index}/{total}] {case['id']} seed={seed}: already recorded; skipped", flush=True)
                continue
            directory.mkdir(parents=True, exist_ok=True)
            # An abruptly killed attempt may already have files. Preserve them;
            # every replacement attempt has its own directory.
            attempt = 1
            while (directory/f"attempt_{attempt:03d}").exists():
                attempt += 1
            attempt_dir = directory/f"attempt_{attempt:03d}"
            attempt_dir.mkdir()
            output = attempt_dir/"execution"
            command = [sys.executable, "-u", str(project/"run_demo.py"), "--output", str(output),
                       "--seed", str(seed), "--speed", str(protocol["speed"]),
                       "--clearance", str(protocol["clearance"]),
                       "--max-seconds", str(protocol["max_seconds"]),
                       "--obstacle-y", str(case["y"]), "--obstacle-half-width", str(case["half_width"])]
            if case["no_obstacle"]:
                command += ["--no-obstacle"]
            for flag in ("a1", "policy"):
                if protocol[flag]:
                    command += ["--"+flag, protocol[flag]]
            print(f"[{index}/{total}] {case['name']} seed={seed}: running", flush=True)
            log = attempt_dir/"console.log"
            try:
                status, code, elapsed = execute(command, log, protocol["wall_timeout"], project)
            except OSError as exc:
                status, code, elapsed = "launch_error", None, 0.
                log.write_text(str(exc), encoding="utf-8")
            report = {}
            try:
                value = json.loads((output/"mission.json").read_text(encoding="utf-8"))
                if isinstance(value, dict):
                    report = value
            except (OSError, ValueError):
                if status == "completed":
                    status = "missing_report"
            row = dict(case_id=case["id"], seed=seed, attempt=attempt,
                       returncode=code, process_wall_seconds=elapsed,
                       execution_dir=str(output.relative_to(root)), log=str(log.relative_to(root)))
            row.update(normalize(report, code, status))
            save_json(receipt, row)
            result = summarize(root)
            print(f"  {row['status']}; successes={result['successes']}/{result['attempted']}", flush=True)
            if status == "interrupted":
                print("Stopped. Use the same command with --resume to run pending trials.")
                return 130
    result = summarize(root)
    print(f"Summary: {root/'summary.md'}", flush=True)
    return 0 if result["successes"] == total else 1


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("outputs")/datetime.now().strftime("static_%Y%m%d_%H%M%S"))
    parser.add_argument("--cases", nargs="+", choices=[c["id"] for c in CASES], default=[c["id"] for c in CASES])
    parser.add_argument("--seeds", type=int, nargs="+", default=[7, 19, 42])
    parser.add_argument("--speed", type=float, default=.26)
    parser.add_argument("--clearance", type=float, default=.60)
    parser.add_argument("--max-seconds", type=float, default=120.)
    parser.add_argument("--wall-timeout", type=float, default=300.)
    parser.add_argument("--a1")
    parser.add_argument("--policy")
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--summarize-only", action="store_true")
    parser.add_argument("--list", action="store_true", help="Print protocol without running MuJoCo.")
    parser.add_argument("--skip-preflight", action="store_true", help="Only if the environment was already checked.")
    args = parser.parse_args(argv)
    if len(set(args.seeds)) != len(args.seeds) or len(set(args.cases)) != len(args.cases):
        parser.error("Cases and seeds must be unique.")
    if any(s < 0 or s > 2**32-1 for s in args.seeds):
        parser.error("Seeds must be 0..2**32-1.")
    if not (.05 <= args.speed <= .35 and .45 <= args.clearance <= .8 and
            5 <= args.max_seconds <= 600 and 1 <= args.wall_timeout <= 3600):
        parser.error("Invalid speed, clearance, simulation timeout or wall timeout.")
    return args


def main():
    try:
        return run_suite(parse_args())
    except (ValueError, OSError, KeyError) as exc:
        print(f"Benchmark setup error: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("Stopped. Existing results are preserved.", file=sys.stderr)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
