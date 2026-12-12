#!/usr/bin/env python3
"""Runs every test suite, or the ones named, and prints one line per suite.

    python tests/run_all.py                    # everything
    python tests/run_all.py --quick            # smaller samples in the slow oracle suites
    python tests/run_all.py panel cli          # just these suites (see --list)
    python tests/run_all.py --python C:\\Python312\\python.exe   # run the code under test on another Python
    python tests/run_all.py --base 111         # another checkout's run, on 127.0.0.111 up, beside this one's

Suites that drive the simulator each get their own loopback address (127.0.0.11, .12, ...) and panel port, so
they run side by side (--jobs, default 3). Oracle suites need the oracle environment (.venv-oracle: NumPy, SciPy,
OpenCV and Pinocchio, from conda-forge; see tests/README.md), and the twin's suite the brain's environment
(brain/.venv: MuJoCo; see brain/README.md); without them they're reported SKIP, and the run fails.
Each suite's full output goes to tests/logs/<suite>.out.
"""
import argparse
import os
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
LOGS = os.path.join(HERE, "logs")


def oracle_python():
    for path in (os.path.join(ROOT, ".venv-oracle", "python.exe"), os.path.join(ROOT, ".venv-oracle", "bin", "python")):
        if os.path.isfile(path):
            return path
    return None


def brain_python():
    """The brain's environment (brain/.venv, or UMBRATEK_BRAIN_PYTHON, e.g. a venv on WSL2's own disk; in Linux also
    the venv brain/README.md describes, ~/.venvs/umbratek-brain). Only this platform's: run from WSL2, a Windows venv
    under /mnt/c would run on Windows."""
    own = [os.path.join(ROOT, "brain", ".venv", "Scripts", "python.exe")] if os.name == "nt" else [
        os.path.join(ROOT, "brain", ".venv", "bin", "python"),
        os.path.join(os.path.expanduser("~"), ".venvs", "umbratek-brain", "bin", "python")]
    candidates = [os.environ.get("UMBRATEK_BRAIN_PYTHON") or ""] + own
    return next((p for p in candidates if p and os.path.isfile(p)), None)


def oracle_env(env):
    """The environment with the oracle environment activated: conda's DLLs (LAPACK and the like) load from its
    Library folders, which must be on PATH or NumPy's linear algebra crashes on Windows."""
    prefix = os.path.join(ROOT, ".venv-oracle")
    folders = [prefix] + [os.path.join(prefix, *p) for p in (("Library", "mingw-w64", "bin"), ("Library", "usr", "bin"),
                                                               ("Library", "bin"), ("Scripts",), ("bin",))]
    return dict(env, PATH=os.pathsep.join(folders + [env.get("PATH", "")]), CONDA_PREFIX=prefix)


# name: (what it checks, interpreter ("test" = the runner's Python, "oracle", "brain" or "node"), script and args,
# quick args, timeout s)
SUITES = {
    "cli": ("scripts/arm.py against the simulator", "test", ["cli_tests.py"], None, 600),
    "inproc": ("arm.py interrupted mid-move, in-process", "test", ["inproc_tests.py"], None, 300),
    "panel": ("jog_server.py against the simulator", "test", ["panel_tests.py"], None, 900),
    "freedrive": ("jog panel Stage 5/6 freedrive UI, live TEACH_SENS, mode badges and 100 Hz torque meters",
                  "test", ["freedrive_panel_tests.py"], None, 120),
    "stage7": ("jog panel Stage 7 Payload ID, sealed profiles, Cartesian impedance presets, energy tank and Chromium E2E",
               "test", ["stage7_panel_tests.py"], None, 180),
    "phase8a": ("Phase 8A continuous freedrive path recording, follow_path safety/replay, Stage 7 compliant steps, Retry/Fallback recovery, and Chromium E2E",
                "test", ["phase8a_tests.py"], None, 240),
    "phase8b": ("Phase 8B J6 Tool-I/O (TGPIO RS-485 / 24 V) & Motorized Gripper Stack (FlxiE2, FlxiV), API fail-closed safety, runner grip/tool_io recovery, Chromium E2E, and real C++ Stage 7 AuxIoManager parity",
                "test", ["phase8b_tool_io_tests.py"], None, 300),
    "js": ("the panel's IK, and its collision check against the server's (Node)", "test", ["js_tests.py"], None, 600),
    "collide": ("collision geometry against dense sampling (NumPy)", "oracle", ["collide_tests.py"], None, 300),
    "oracle": ("kinematics, poses and profiles against Pinocchio and SciPy", "oracle", ["oracle_tests.py"], None, 600),
    "geometry": ("frames, calibration, re-mapping, offsets, zones and lines against NumPy, SciPy and Pinocchio",
                 "oracle", ["feature_oracle_tests.py"], None, 900),
    "feature": ("the featureset on the server against the simulator: cell, calibration, moves, runner, teaching",
                "oracle", ["feature_tests.py"], None, 1500),
    "spine": ("planned and learned steps, the brain interface and the safety shell, against the simulator and the stub "
              "brain", "test", ["spine_tests.py"], None, 900),
    "paths": ("check_path against dense sampling along moves", "test", ["path_tests.py", "6"], ["path_tests.py", "2"], 1800),
    "capture": ("the real arm's capture: our kinematics and tools against its measurements", "test",
                ["capture_tests.py"], None, 600),
    "sim": ("the simulator against the capture, and its registers and control port", "test", ["sim_tests.py"], None, 600),
    "twin": ("the twin (brain/twin): its model from the repo's sources, obstacles, cameras, its coupling to the "
             "simulator, both captures replayed; and every HTTP server here binding without a reverse DNS lookup",
             "brain", ["twin_tests.py"], None, 900),
    "phase8c": ("Phase 8C closed-loop real C++ Stage 7 + s8c-real-arm-v1 MuJoCo Contact Lab: ADRA PTY protocol, "
                "Payload ID, Peg-in-Hole, Pen 20 mm Z mis-teach, Chess placement, obstacle guard + Phase 8A recovery, "
                "and live Jog Panel round-trip",
                "brain", ["phase8c_contact_lab_tests.py"], None, 600),
    "tending": ("grippers and grasp checks, patterns and their counters, interlocks, Retry and Fallback, safe home, "
                "calling the owner and touch-up, against the simulator and the stub brain", "test",
                ["tending_tests.py"], None, 900),
}


def run_suite(name, index, args, results):
    _, interpreter, script, quick, timeout = SUITES[name]
    argv = list(quick if args.quick and quick else script)
    env = dict(os.environ, UTRA_TEST_HOST=f"127.0.0.{args.base + index}",
               UTRA_TEST_HTTP_PORT=str(8800 + args.base - 11 + index),
               UTRA_TEST_LOGS=LOGS, UTRA_TEST_PY=args.python or sys.executable, PYTHONIOENCODING="utf-8",
               PYTHONUNBUFFERED="1")
    if interpreter == "oracle":
        exe = oracle_python()
        if exe is None:
            results[name] = ("SKIP", 0.0, "no oracle environment (.venv-oracle): see tests/README.md")
            return
    elif interpreter == "brain":
        exe = brain_python()
        if exe is None:
            results[name] = ("SKIP", 0.0, "no brain environment (brain/.venv): see brain/README.md")
            return
    else:
        exe = sys.executable
    if interpreter == "oracle":
        env = oracle_env(env)
    out_path = os.path.join(LOGS, f"{name}.out")
    t0 = time.monotonic()
    with open(out_path, "w", encoding="utf-8") as out:
        try:
            code = subprocess.run([exe, os.path.join(HERE, argv[0]), *argv[1:]], cwd=ROOT, env=env,
                                  stdout=out, stderr=subprocess.STDOUT, timeout=timeout).returncode
        except subprocess.TimeoutExpired:
            code = "timeout"
    took = time.monotonic() - t0
    with open(out_path, encoding="utf-8", errors="replace") as f:
        lines = f.read().splitlines()
    summary = next((line.strip() for line in reversed(lines) if line.strip()), "")
    results[name] = ("PASS" if code == 0 else "FAIL", took, summary if code != "timeout" else f"timed out after {timeout} s")


def main():
    parser = argparse.ArgumentParser(description="Run the test suites.")
    parser.add_argument("suites", nargs="*", help="suites to run (default: all)")
    parser.add_argument("--quick", action="store_true", help="smaller samples in the slow oracle suites")
    parser.add_argument("--jobs", type=int, default=3, help="suites to run at once (default 3)")
    parser.add_argument("--python", help="Python that runs the code under test (default: this one)")
    parser.add_argument("--base", type=int, default=11,
                        help="first loopback address's last number, 127.0.0.BASE (default 11), panel ports from "
                             "8800 + BASE - 11: another base keeps a second checkout's run clear of this one")
    parser.add_argument("--list", action="store_true", help="list the suites and exit")
    args = parser.parse_args()
    if not 1 <= args.base <= 254 - len(SUITES):
        parser.error(f"--base must be 1 to {254 - len(SUITES)}")
    if args.list:
        for name, (what, interpreter, *_rest) in SUITES.items():
            marked = interpreter in ("oracle", "brain")
            print(f"  {name:<10} {what}{f' [{interpreter}]' if marked else ''}")
        return 0
    names = args.suites or list(SUITES)
    unknown = [n for n in names if n not in SUITES]
    if unknown:
        parser.error(f"unknown suite(s): {', '.join(unknown)}; see --list")
    os.makedirs(LOGS, exist_ok=True)
    print(f"Testing with {args.python or sys.executable}; oracle environment: {oracle_python() or 'MISSING'}; "
          f"brain environment: {brain_python() or 'MISSING'}")
    results, pending, running = {}, list(enumerate(names)), []
    t0 = time.monotonic()
    while pending or running:
        while pending and len(running) < max(1, args.jobs):
            index, name = pending.pop(0)
            thread = threading.Thread(target=run_suite, args=(name, list(SUITES).index(name), args, results))
            thread.start()
            running.append((name, thread))
        for name, thread in list(running):
            if not thread.is_alive():
                running.remove((name, thread))
                status, took, summary = results[name]
                print(f"{status:<4} {name:<10} {took:6.1f}s  {summary}", flush=True)
        time.sleep(0.1)
    failed = [n for n in names if results[n][0] != "PASS"]
    print(f"\n{len(names) - len(failed)}/{len(names)} suites passed in {time.monotonic() - t0:.0f} s"
          + (f"; see tests/logs/<suite>.out for {', '.join(failed)}" if failed else ""))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
