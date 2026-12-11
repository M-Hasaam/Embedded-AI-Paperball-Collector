"""Run the dashboard's tests and print only what failed.

    python tools/run_tests.py           the quick tests that match what you changed (against the last commit)
    python tools/run_tests.py --quick   every quick test
    python tools/run_tests.py --all     everything, the slow simulation runs too (before pushing; CI runs this)
    python tools/run_tests.py --all --fail-fast   stop at the first failing file: the running ones are killed, the rest never start
    python tools/run_tests.py --hook    for Claude Code's Stop hook: silent when nothing fails, and does nothing when no file
                                        has changed since it last passed

Each test file runs on its own, several at once. The full output of each is in .test-logs/."""
import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DASHBOARD = ROOT / "Dashboard"
TESTS = DASHBOARD / "tests"
LOGS = ROOT / ".test-logs"
PASSED = LOGS / "hook-passed.txt"       # what the hook last tested with success
SLOW = ("test_sim_dashboard", "test_sim_end_to_end", "test_sim_obstacle_runs", "test_sim_speed", "test_arena_dashboard",
        "test_search_memory_runs")       # whole simulated runs: minutes
TIMEOUT_S = 1800
STOP = threading.Event()                # set by --fail-fast at the first failure


def every_test():
    return sorted(path.stem for path in TESTS.glob("test_*.py"))


def changed_files():
    """Paths (from the repository's root) changed since the last commit, new files included."""
    out = []
    for command in (["git", "diff", "--name-only", "HEAD"], ["git", "ls-files", "--others", "--exclude-standard"]):
        out += subprocess.run(command, cwd=ROOT, capture_output=True, text=True, check=True).stdout.splitlines()
    return out


def tests_for(files):
    """The quick tests these changed files call for. A helper module: the tests that import it. dashboard.py, or any other
    file of the dashboard: all of them."""
    chosen = set()
    quick = [name for name in every_test() if name not in SLOW]
    for name in files:
        path = Path(name)
        if not name.startswith("Dashboard/") or path.suffix == ".md" or name.startswith("Dashboard/data/"):
            continue
        if path.parent.name == "tests" and path.stem.startswith("test_"):
            chosen.add(path.stem)                                   # a changed test runs, slow or not
        elif path.parent.name == "helpers" and path.suffix == ".py":
            uses = re.compile(rf"helpers\.{path.stem}\b|from helpers import [^\n]*\b{path.stem}\b")
            using = [t for t in quick if uses.search((TESTS / f"{t}.py").read_text(encoding="utf-8"))]
            chosen.update(using or quick)                           # no test of its own: it can only be reached through others
        else:
            chosen.update(quick)
    return sorted(chosen & set(every_test()))


def fingerprint(files):
    """A hash of the changed dashboard files as they are now: the same one means there is nothing new to test."""
    digest = hashlib.sha256()
    for name in sorted(set(files)):
        if not name.startswith("Dashboard/") or name.endswith(".md") or name.startswith("Dashboard/data/"):
            continue
        path = ROOT / name
        digest.update(name.encode("utf-8") + b"\0" + (path.read_bytes() if path.is_file() else b"deleted") + b"\0")
    return digest.hexdigest()


def run(name):
    """(name, passed, the lines saying what failed). With --fail-fast a file that has not started does not start, and a running one
    is killed, once any other file has failed."""
    if STOP.is_set():
        return name, True, []
    log = LOGS / f"{name}.log"
    env = {**os.environ, "PYTHONIOENCODING": "utf-8"}
    with open(log, "w", encoding="utf-8") as out:
        process = subprocess.Popen([sys.executable, "-m", "unittest", f"tests.{name}"], cwd=DASHBOARD, stdout=out,
                                   stderr=subprocess.STDOUT, env=env)
        started = time.monotonic()
        while process.poll() is None:
            if STOP.is_set():
                process.kill()
                process.wait()
                return name, True, []                                    # stopped on purpose, not a failure of its own
            if time.monotonic() - started > TIMEOUT_S:
                process.kill()
                process.wait()
                return name, False, [f"took more than {TIMEOUT_S} s"]
            time.sleep(0.5)
        code = process.returncode
    if code == 0:
        return name, True, []
    lines = log.read_text(encoding="utf-8", errors="replace").splitlines()
    why = [line[:200] for line in lines if re.match(r"(FAIL|ERROR):|\w*(Error|Exception):", line)]
    return name, False, why[:8] or [line[:200] for line in lines[-5:]]


def main():
    global TIMEOUT_S
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--all", action="store_true")
    group.add_argument("--quick", action="store_true")
    parser.add_argument("--hook", action="store_true")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--fail-fast", action="store_true", help="stop at the first failing test file")
    parser.add_argument("--timeout", type=int, default=TIMEOUT_S, help="seconds one test file may take (default %(default)s)")
    args = parser.parse_args()

    if args.hook:
        try:
            if json.load(sys.stdin).get("stop_hook_active"):        # it has just reported: do not loop
                return 0
        except ValueError:
            pass
    seen = None
    if args.all:
        names = every_test()
    elif args.quick:
        names = [name for name in every_test() if name not in SLOW]
    else:
        files = changed_files()
        names = tests_for(files)
        if args.hook:
            seen = fingerprint(files)
            if PASSED.is_file() and PASSED.read_text(encoding="utf-8") == seen:
                return 0
            names = [name for name in names if name not in SLOW]
    if not names:
        if not args.hook:
            print("no tests to run for what has changed")
        return 0

    TIMEOUT_S = args.timeout
    names = sorted(names, key=lambda name: name in SLOW)               # the quick files first: a failure shows up in minutes
    LOGS.mkdir(exist_ok=True)

    def run_and_stop(name):
        result = run(name)
        if args.fail_fast and not result[1]:
            STOP.set()
        return result

    with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        results = list(pool.map(run_and_stop, names))
    if STOP.is_set():
        print("stopped at the first failure (--fail-fast): the files not shown were not all run", file=sys.stderr if args.hook else sys.stdout)
    failed = [(name, why) for name, passed, why in results if not passed]
    if not failed:
        if seen is not None:
            PASSED.write_text(seen, encoding="utf-8")
        if not args.hook:
            print(f"passed: {len(names)} test files")
        return 0
    out = sys.stderr if args.hook else sys.stdout
    print(f"FAILED: {len(failed)} of {len(names)} test files (full output in {LOGS})", file=out)
    for name, why in failed:
        print(f"  {name}", file=out)
        for line in why:
            print(f"    {line}", file=out)
    return 2 if args.hook else 1                                    # 2 makes a Claude Code hook hand the lines to Claude


if __name__ == "__main__":
    sys.exit(main())
