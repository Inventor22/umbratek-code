"""In-process interruption tests for scripts/arm.py against tools/utra_sim.py.

    python tests/inproc_tests.py            # runs every case, each in its own process against its own simulator
    python tests/inproc_tests.py CASE       # one case, against a simulator that's already running
"""
import importlib.util
import io
import math
import os
import subprocess
import sys
import threading
import time
import types
from contextlib import redirect_stderr, redirect_stdout

from simrig import ARM_CLI, HOST, PY, SCRIPTS, start_sim, stop

LOCAL = HOST
UNIT_CASES = ("stage4_compat",)
CASES = ("ctrl_c_mid_move", "ctrl_c_during_prepare", "stop_with_sdk_lock_held", "stop_unreachable")


def load_cli():
    spec = importlib.util.spec_from_file_location("armcli", ARM_CLI)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def run(m, argv):
    out, err = io.StringIO(), io.StringIO()
    with redirect_stdout(out), redirect_stderr(err):
        code = m.main(argv)
    return code, out.getvalue() + err.getvalue()


def run_stage4_compat(m):
    """Offline unit tests for Stage 4a/4b TCP bridge compatibility in arm.py and executor.py."""
    failures = []

    def check(name, cond, detail=""):
        if not cond:
            failures.append(f"{name}: {detail}")
        print(f"  {'PASS' if cond else 'FAIL'} {name}{'' if cond else ' <-- ' + str(detail)}")

    # 1. arm.version_text(): split stock date-suffixed strings; keep Stage 4a/4b strings intact.
    check("version_text splits stock date-suffixed SW version",
          m.version_text("739c89bb822021-12-18") == "739c89bb82 / 2021-12-18",
          m.version_text("739c89bb822021-12-18"))
    check("version_text keeps Stage 4b release string intact",
          m.version_text("s4b-boot-69f2d80") == "s4b-boot-69f2d80",
          m.version_text("s4b-boot-69f2d80"))
    check("version_text trims NUL padding on Stage 4b release string",
          m.version_text("s4b-boot-69f2d80\x00\x00\x00\x00") == "s4b-boot-69f2d80",
          m.version_text("s4b-boot-69f2d80\x00\x00\x00\x00"))
    check("version_text keeps 20-byte Stage 4a release string intact",
          m.version_text("s4a-commission-238e7") == "s4a-commission-238e7",
          m.version_text("s4a-commission-238e7"))
    check("version_text does not split short strings with trailing digits",
          m.version_text("s4b-v1.0-012") == "s4b-v1.0-012",
          m.version_text("s4b-v1.0-012"))
    check("version_text keeps stock HW version without date suffix intact",
          m.version_text("0001110001  x86J1900") == "0001110001  x86J1900",
          m.version_text("0001110001  x86J1900"))

    # 2. arm._stop_via(): accept state 2 (Stage 4a/4b armed-hold) and 4 (stock) only when queued == 0 and stop succeeded.
    class FakeStopArm:
        def __init__(self, stop_ret=0, polls=()):
            self.mutex = threading.Lock()
            self.stop_ret = stop_ret
            self.polls = list(polls)
            self.poll_calls = 0

        def set_motion_status(self, state):
            return self.stop_ret

        def get_motion_status(self):
            idx = min(self.poll_calls, len(self.polls) - 1)
            return self.polls[idx][0]

        def get_cmd_num(self):
            idx = min(self.poll_calls, len(self.polls) - 1)
            self.poll_calls += 1
            return self.polls[idx][1]

    orig_sleep = m.time.sleep
    m.time.sleep = lambda _: None
    try:
        a = FakeStopArm(0, [((0, 1), (0, 1)), ((0, 2), (0, 0))])
        check("_stop_via confirms Stage 4a/4b stop-to-hold (state=2, queued=0)",
              m._stop_via(a, time.monotonic() + 1.0, 0.0) and a.poll_calls == 2, a.poll_calls)

        a = FakeStopArm(0, [((0, 4), (0, 0))])
        check("_stop_via preserves stock stop confirmation (state=4, queued=0)",
              m._stop_via(a, time.monotonic() + 1.0, 0.0) and a.poll_calls == 1, a.poll_calls)

        a = FakeStopArm(0, [((0, 2), (0, 1)), ((0, 2), (0, 1)), ((0, 2), (0, 0))])
        check("_stop_via waits until queued == 0 even when state == 2",
              m._stop_via(a, time.monotonic() + 1.0, 0.0) and a.poll_calls == 3, a.poll_calls)

        a = FakeStopArm(0, [((0, 2), (0, 1))])
        check("_stop_via refuses confirmation if queued stays non-zero",
              not m._stop_via(a, time.monotonic() + 0.05, 0.0), a.poll_calls)

        a = FakeStopArm(-5, [((0, 2), (0, 0))])
        check("_stop_via rejects refused set_motion_status(4) (-5)",
              not m._stop_via(a, time.monotonic() + 1.0, 0.0) and a.poll_calls == 0, a.poll_calls)

        a = FakeStopArm(0, [((0, 1), (0, 0))])
        check("_stop_via does not confirm while still moving (state=1)",
              not m._stop_via(a, time.monotonic() + 0.05, 0.0), a.poll_calls)

        # 3. arm._stop_once(): raw UTRC fallback accepts b"\x02" and b"\x04" when queued == bytes(4) and write ack is empty.
        orig_conn, orig_utrc = m.socket.create_connection, m.utrc_request

        class DummySock:
            def __enter__(self):
                return self

            def __exit__(self, *exc):
                return False

        def run_stop_once(replies):
            it = iter(replies)
            last = [None]

            def fake_utrc(sock, rw, cmd, payload=b"", timeout=2.0):
                try:
                    last[0] = next(it)
                except StopIteration:
                    pass
                return last[0]

            m.socket.create_connection = lambda addr, timeout=1.0: DummySock()
            m.utrc_request = fake_utrc
            return m._stop_once("127.0.0.1")

        try:
            check("_stop_once confirms Stage 4a/4b state b'\\x02' with queued == 0",
                  run_stop_once([(0, b""), (0, b"\x02"), (0, bytes(4))]))
            check("_stop_once confirms stock state b'\\x04' with queued == 0",
                  run_stop_once([(0, b""), (0, b"\x04"), (0, bytes(4))]))
            check("_stop_once rejects non-zero queued count",
                  not run_stop_once([(0, b""), (0, b"\x02"), (0, b"\x00\x00\x00\x01")]))
            check("_stop_once rejects 3-byte Stage 4a refusal on stop write",
                  not run_stop_once([(0, b"\x00\x00\x00"), (0, b"\x02"), (0, bytes(4))]))
            check("_stop_once rejects 3-byte refusal payload on state read even if byte 0 is 0x02",
                  not run_stop_once([(0, b""), (0, b"\x02\x00\x00"), (0, bytes(4))]))
        finally:
            m.socket.create_connection, m.utrc_request = orig_conn, orig_utrc

        # 4. arm.prepare_for_motion(): skip redundant reset_err() while armed and error-free.
        class FakePrepArm:
            def __init__(self, enabled, err, refuse_reset_when_armed=False):
                self.enabled = enabled
                self.err = err
                self.state = 2 if enabled == 0x3F else 4
                self.refuse_reset_when_armed = refuse_reset_when_armed
                self.calls = []

            def get_error_code(self):
                return 0, [self.err, 0]

            def get_motion_enable(self):
                return 0, self.enabled

            def get_motion_status(self):
                return 0, self.state

            def reset_err(self):
                self.calls.append("reset_err")
                if self.refuse_reset_when_armed and self.enabled == 0x3F:
                    return -5
                self.err = 0
                return 0

            def set_motion_mode(self, mode):
                self.calls.append(("mode", mode))
                return 0

            def set_motion_enable(self, axis, on):
                self.calls.append(("enable", axis, on))
                self.enabled = 0x3F if on else 0
                return 0

            def set_motion_status(self, state):
                self.calls.append(("status", state))
                self.state = 2 if state == 0 else state
                return 0

        armed = FakePrepArm(enabled=0x3F, err=0, refuse_reset_when_armed=True)
        m.prepare_for_motion(armed, 6, reset=True)
        check("prepare_for_motion skips reset_err when armed and error-free",
              "reset_err" not in armed.calls, armed.calls)

        disarmed = FakePrepArm(enabled=0x00, err=0, refuse_reset_when_armed=True)
        m.prepare_for_motion(disarmed, 6, reset=True)
        check("prepare_for_motion calls reset_err when disarmed",
              disarmed.calls[:1] == ["reset_err"], disarmed.calls)

        partial = FakePrepArm(enabled=0x1F, err=0)
        m.prepare_for_motion(partial, 6, reset=True)
        check("prepare_for_motion calls reset_err when not all axes are enabled",
              partial.calls[:1] == ["reset_err"], partial.calls)

        errored = FakePrepArm(enabled=0x3F, err=7)
        m.prepare_for_motion(errored, 6, reset=True)
        check("prepare_for_motion calls reset_err when an error is active",
              errored.calls[:1] == ["reset_err"], errored.calls)

        no_reset = FakePrepArm(enabled=0x00, err=0)
        m.prepare_for_motion(no_reset, 6, reset=False)
        check("prepare_for_motion respects reset=False even when disarmed",
              "reset_err" not in no_reset.calls, no_reset.calls)
    finally:
        m.time.sleep = orig_sleep

    # 5. executor.Executor: wait for frame["queued"] == 0 before marking a segment arrived.
    if SCRIPTS not in sys.path:
        sys.path.insert(0, SCRIPTS)
    import executor
    import utra_model

    model = utra_model.ArmModel()
    q0 = [0.0, -30.0, 50.0, -10.0, 90.0, 0.0]
    q1 = [0.0, -30.0, 50.0, -10.0, 90.0, 5.0]
    q2 = [0.0, -30.0, 50.0, -10.0, 90.0, 10.0]

    def mk_frame(q_deg, status, queued):
        return {"status": status, "mode": 0, "enable": 0x3F, "err": 0, "warn": 0,
                "queued": queued, "joints": [math.radians(v) for v in q_deg]}

    class FakePanel:
        def __init__(self, timeline):
            self.model = model
            self.mask = 0x3F
            self.lock = threading.Lock()
            self.timeline = list(timeline)
            self.idx = 0
            self.frame = self.timeline[0]
            self.frame_at = time.monotonic()
            self.sent_at_idx = []
            self.stops = []
            self.arm = types.SimpleNamespace(moveto_joint_p2p=self._move_joint)

        def _move_joint(self, goal, speed, acc, mvtime):
            self.sent_at_idx.append((self.idx, [round(math.degrees(v), 2) for v in goal]))
            return 0

        def advance(self, _dt):
            if self.idx + 1 < len(self.timeline):
                self.idx += 1
            self.frame = self.timeline[self.idx]
            self.frame_at = time.monotonic()

        def stop(self, reason):
            self.stops.append(reason)
            return True, "stopped"

    # Frame 0: ready; Frame 1: moving seg1 (queued=1); Frame 2: at q1, status=2, STILL queued=1 (must wait!);
    # Frame 3: at q1, status=2, queued=0 (seg1 arrives -> seg2 sent); Frame 4: moving seg2; Frame 5: arrived seg2.
    timeline = [
        mk_frame(q0, 2, 0),
        mk_frame([0.0, -30.0, 50.0, -10.0, 90.0, 2.5], 1, 1),
        mk_frame(q1, 2, 1),
        mk_frame(q1, 2, 0),
        mk_frame([0.0, -30.0, 50.0, -10.0, 90.0, 7.5], 1, 1),
        mk_frame(q2, 2, 0),
    ]
    panel = FakePanel(timeline)
    plan = types.SimpleNamespace(kind="joint", start=q0, segments=[(q1, 10.0, 50.0), (q2, 10.0, 50.0)],
                                 segment_durations=[1.0, 1.0], duration=2.0)
    events = []
    ex = executor.Executor(panel, sleep=panel.advance)
    ex.execute(plan, on_event=lambda kind, **detail: events.append((kind, panel.idx, detail)))
    arrivals = [(idx, d["segment"]) for kind, idx, d in events if kind == "move.arrived"]
    check("executor waits for frame['queued'] == 0 before arriving and sending next segment",
          arrivals == [(3, 1), (5, 2)] and [idx for idx, _ in panel.sent_at_idx] == [0, 3],
          (arrivals, panel.sent_at_idx))

    # Stuck queue: frame reaches goal with status=2, seen_moving=True, but queued stays 1 -> must fail on budget.
    clock = [100.0]
    orig_mono = executor.time.monotonic
    executor.time.monotonic = lambda: clock[0]
    try:
        stuck_timeline = [
            mk_frame(q0, 2, 0),
            mk_frame([0.0, -30.0, 50.0, -10.0, 90.0, 2.5], 1, 1),
            mk_frame(q1, 2, 1),
        ]
        stuck_panel = FakePanel(stuck_timeline)

        def step_stuck(dt):
            clock[0] += 0.5
            stuck_panel.advance(dt)

        stuck_plan = types.SimpleNamespace(kind="joint", start=q0, segments=[(q1, 10.0, 50.0)],
                                           segment_durations=[0.5], duration=0.5)
        try:
            executor.Executor(stuck_panel, sleep=step_stuck).execute(stuck_plan)
            failed_msg = ""
        except executor.MoveFailed as e:
            failed_msg = str(e)
        check("executor times out and stops if queued never drains to 0",
              "didn't arrive" in failed_msg and len(stuck_panel.stops) == 1,
              (failed_msg, stuck_panel.stops))
    finally:
        executor.time.monotonic = orig_mono

    ok = not failures
    print("PASS" if ok else "FAIL", "stage4_compat", f"{len(failures)} failure(s)" if failures else "all checks passed")
    return ok


def case(which):
    m = load_cli()
    if which == "stage4_compat":
        ok = run_stage4_compat(m)
    elif which == "ctrl_c_mid_move":
        original = m.StatusReport.read
        seen = {"moving": 0}

        def read(self):
            frame = original(self)
            if frame["status"] == 1:
                seen["moving"] += 1
                if seen["moving"] == 3:
                    raise KeyboardInterrupt
            return frame

        m.StatusReport.read = read
        code, text = run(m, ["jog", LOCAL, "-j", "6", "-d", "10", "--speed", "5", "--yes"])
        ok = code == 1 and "Interrupted. Sent stop; the controller confirmed" in text and seen["moving"] == 3
        print("PASS" if ok else "FAIL", which, code, text.strip().splitlines()[-1])

    elif which == "ctrl_c_during_prepare":
        def prepare(arm, axis):
            arm.reset_err()
            raise KeyboardInterrupt

        m.prepare_for_motion = prepare
        code, text = run(m, ["jog", LOCAL, "-j", "6", "-d", "5", "--yes"])
        ok = code == 1 and "Interrupted. Sent stop; the controller confirmed" in text
        print("PASS" if ok else "FAIL", which, code, text.strip().splitlines()[-1])

    elif which == "stop_with_sdk_lock_held":
        with redirect_stdout(io.StringIO()):
            arm = m.open_arm(LOCAL)
        arm.mutex.acquire()  # what an interrupted SDK request leaves behind
        t0 = time.monotonic()
        confirmed = m.stop_arm(LOCAL, arm)
        dt = time.monotonic() - t0
        ok = confirmed and dt < 2
        print("PASS" if ok else "FAIL", which, f"confirmed={confirmed} in {dt:.2f}s")

    elif which == "stop_unreachable":
        t0 = time.monotonic()
        confirmed = m.stop_arm("192.0.2.1")
        dt = time.monotonic() - t0
        err = m.abort_motion("192.0.2.1", None, "Test.")
        ok = not confirmed and dt < 4 and "press the hardware E-stop" in str(err)
        print("PASS" if ok else "FAIL", which, f"confirmed={confirmed} in {dt:.1f}s; message: {err}")
    else:
        raise SystemExit(f"unknown case {which!r}")
    sys.stdout.flush()
    os._exit(0 if ok else 1)  # the SDK's receive thread would keep the process alive


def main():
    failures = 0
    print(f"code under test runs on: {PY}")
    for which in UNIT_CASES:
        r = subprocess.run([PY, os.path.abspath(__file__), which], capture_output=True, text=True, timeout=60)
        line = (r.stdout.strip().splitlines() or ["(no output)"])[-1]
        ok = r.returncode == 0 and line.startswith("PASS")
        failures += not ok
        print(f"  {'PASS' if ok else 'FAIL'} {line if ok else r.stdout.strip() + '  ' + r.stderr.strip()[-400:]}")
    for which in CASES:
        sim, _ = start_sim((), f"inproc_{which}.log")
        try:
            r = subprocess.run([PY, os.path.abspath(__file__), which], capture_output=True, text=True, timeout=60)
        finally:
            stop(sim)
        line = (r.stdout.strip().splitlines() or ["(no output)"])[-1]
        ok = r.returncode == 0 and line.startswith("PASS")
        failures += not ok
        print(f"  {'PASS' if ok else 'FAIL'} {line if ok else line + '  ' + r.stderr.strip()[-400:]}")
    print(f"\n{failures} failure(s)")
    return 1 if failures else 0


if __name__ == "__main__":
    if len(sys.argv) > 1:
        case(sys.argv[1])
    sys.exit(main())
