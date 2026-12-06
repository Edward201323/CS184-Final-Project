#!/usr/bin/env python3
"""Check drive_arm.py against a simulated arm. Needs no hardware and takes a few seconds.

    python streamer/test_drive_arm.py

Uses the simulated servos, clock and socket of test_play_on_arm.py.
"""

import contextlib
import io
import os
import signal

import drive_arm as D
import play_on_arm as P
import test_play_on_arm as T
from stream_angles import JOINTS

CAL, REST, DEG = T.CAL, T.REST, P.TICKS_PER_DEGREE
LIFT = JOINTS.index("shoulder_lift")


class Script:
    """Stands in for the sliders: asks for each pose from its time on, and finishes at `quit_at`.

    `steps` is a list of (clock time, pose in ticks). With `quit_at` None it
    never finishes, as when the simulator is still open.
    """

    def __init__(self, clock, steps, quit_at):
        self.clock, self.steps, self.quit_at = clock, steps, quit_at
        self.done = False

    def poll(self):
        if self.quit_at is not None and self.clock.t >= self.quit_at:
            self.done = True
        asked = [pose for at, pose in self.steps if at <= self.clock.t]
        return T.angles(asked[-1]) if asked else None


class WeakBus(T.FakeBus):
    """Simulated servos with one weak joint, and a supply that can sag.

    `weak` is (joint index, degrees/s it can manage), as a motor lifting the
    arm against gravity. `frozen` is a (from, to) span of clock time in which
    that joint cannot move at all. `sag` is a span in which the supply reads 4.0 V.
    """

    weak = frozen = sag = None

    def _advance(self):
        dt, self.updated = self.clock.t - self.updated, self.clock.t
        for i in self.stiff:
            speed = 250
            if self.weak and self.weak[0] == i:
                speed = 0 if self.frozen and self.frozen[0] <= self.clock.t < self.frozen[1] else self.weak[1]
            cap = speed * DEG * dt
            self.position[i] += max(-cap, min(cap, (self.goal[i] - self.position[i]) * min(1, 25 * dt)))

    def sync_read(self, name, normalize=True, num_retry=0):
        if name == "Present_Voltage" and self.sag and self.sag[0] <= self.clock.t < self.sag[1]:
            self._answer()
            return dict.fromkeys(JOINTS, 40)
        return super().sync_read(name, normalize, num_retry)


def run(name, start, steps, quit_at, wall=None, ctrl_c_at=(), silent=None, reboot_at=None, stays_stiff=False,
        weak=None, frozen=None, sag=None):
    clock = T.Clock()
    bus = (WeakBus if weak or sag else T.FakeBus)(clock, start, wall, silent, reboot_at)
    bus.weak, bus.frozen, bus.sag = weak, frozen, sag
    P.time = clock
    P.socket = wire = T.FakeSocket()  # so no test sends anything to a simulator that is running
    bus.datagrams = wire.datagrams
    for t in ctrl_c_at:
        clock.events.append((t, lambda: signal.raise_signal(signal.SIGINT)))
    output = io.StringIO()
    with contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
        code = D.drive(bus, CAL, Script(clock, steps, quit_at))
    assert signal.getsignal(signal.SIGINT) is signal.default_int_handler, "Ctrl-C handler not restored"
    assert bus.torque == stays_stiff, "torque left on"
    T.check_datagrams(bus)
    lines = [line for line in output.getvalue().strip().split("\n") if not line.startswith(("RANGES", "POSE"))]
    print(f"\n{name}: exit {code}, {clock.t:.1f} s")
    print("    | " + "\n    | ".join(lines))
    return bus, code, clock, output.getvalue()


def main():
    up = [2400, 1700, 2000, 2000, 2400, 3000]  # a pose well away from rest, in ticks
    side = [1500, 1500, 2600, 2400, 1500, 2100]

    bus, code, clock, text = run("A. Two slider moves, then Done", REST, [(1.0, up), (6.0, side)], quit_at=11.0)
    assert code == 0 and T.off_rest(bus) <= 2
    steps = T.steps_of(bus.sent)
    reached = [pose for pose in bus.sent if P.farthest(pose, up) <= 2]
    print(f"    fastest step {T.speed_of(max(steps)):.0f} deg/s, reached the first pose: {bool(reached)},"
          f" let go {T.off_rest(bus)} ticks from rest, {len(bus.datagrams)} datagrams")
    assert reached, "never got to the pose the sliders asked for"
    assert max(steps) <= P.step_for(D.EDIT_SPEED), "moved faster than the cap"
    assert P.RETURN_SPEED == 60, "play_on_arm.py's own return speed must be put back afterwards"
    ranges = next(line for line in text.split("\n") if line.startswith("RANGES")).split()[1:]
    pose = next(line for line in text.split("\n") if line.startswith("POSE")).split()[1:]
    assert len(ranges) == 12 and len(pose) == 6, "the simulator needs both lines to draw the sliders"
    assert all(float(low) < float(high) for low, high in zip(ranges[::2], ranges[1::2]))
    assert [round(float(v), 4) for v in pose] == [round(v, 4) for v in T.angles(REST)]

    lying = [2046, 1500, 2500, 2800, 2010, 2045]  # not at rest: shoulder half up, elbow half open
    rest = P.rest_pose(CAL)
    bus, code, clock, text = run("B. Arm not at rest when started: folds to rest first", lying, [(12.0, up)], quit_at=18.0)
    assert "Folding it there first" in text and code == 0
    assert P.farthest(bus.released_at, rest) <= D.SETTLE_TICKS, "must end at rest, not where it was lying"
    arrived = next(k for k, pose in enumerate(bus.sent) if pose == rest)
    folding = T.steps_of([lying] + bus.sent[: arrived + 1])
    print(f"    folded to rest in {arrived / 60:.1f} s at up to {T.speed_of(max(folding)):.0f} deg/s, then followed the sliders")
    assert max(folding) <= P.step_for(P.FOLD_SPEED) + 1, "folded to rest too fast"
    assert [p for p in bus.sent if P.farthest(p, up) <= 2], "did not follow the sliders after folding"

    bus, code, clock, text = run("B2. Not at rest, and the elbow will not move", lying, [(12.0, up)], quit_at=18.0,
                                 weak=(JOINTS.index("elbow_flex"), 120), frozen=(0.0, 1e9))
    assert code == 1 and "Could not fold the arm to rest" in text

    beyond = [9000, -500, 9000, -500, 2000, 9000]  # far outside every calibrated range
    bus, code, clock, _ = run("C. Sliders asking for poses outside the limits", REST, [(0.5, beyond)], quit_at=8.0)
    assert code == 0 and T.off_rest(bus) <= 2  # the simulated servos refuse any goal outside the range

    bus, code, clock, _ = run("D. Shoulder lift blocked at tick 1300", REST, [(1.0, up)], quit_at=None, wall=(LIFT, 1300))
    assert code == 1 and T.off_rest(bus) <= 2, "must go back to rest by itself when a joint is blocked"

    bus, code, clock, _ = run("E. Ctrl-C once: back to rest", REST, [(1.0, up)], quit_at=None, ctrl_c_at=[4.0])
    assert code == 0 and T.off_rest(bus) <= 2

    bus, code, clock, _ = run("F. Ctrl-C twice: lets go at once", REST, [(1.0, up)], quit_at=None, ctrl_c_at=[4.0, 4.5])
    assert code == 1 and clock.t < 4.6 and T.off_rest(bus) > 50

    bus, code, clock, _ = run("G. Done straight away, nothing asked for", REST, [], quit_at=0.5)
    assert code == 0 and T.off_rest(bus) <= 2 and max(T.steps_of(bus.sent), default=0) == 0, "moved without being asked"

    bus, code, clock, _ = run("H. Servos silent from 3.0 s to 3.4 s, still holding", REST, [(1.0, up)], quit_at=None, silent=(3.0, 3.4))
    assert code == 1 and T.off_rest(bus) <= 2, "a short dropout must not drop the arm"

    bus, code, clock, _ = run("I. Power dip at 3.0 s: servos restart", REST, [(1.0, up)], quit_at=None, silent=(3.0, 3.6), reboot_at=3.0)
    assert code == 1 and bus.rebooted and bus.goals_after_reboot <= 1, "goals sent to servos that had restarted"

    # A long wander that keeps returning to the same places must not make the way home long.
    wander = [(1.0 + 4 * k, up if k % 2 == 0 else side) for k in range(8)]
    bus, code, clock, _ = run("J. Back and forth eight times, then Done", REST, wander, quit_at=34.0)
    home_seconds = clock.t - 34.0
    print(f"    way home took {home_seconds:.1f} s")
    assert code == 0 and T.off_rest(bus) <= 2 and home_seconds < 25

    # The real input: lines on a pipe, a pose, rubbish, then the simulator going away.
    read_end, write_end = os.pipe()
    goals = D.Goals(os.fdopen(read_end, "rb", buffering=0))
    assert goals.poll() is None and not goals.done
    os.write(write_end, b"0.1 -1.5 1.6 1.2 0.3 0.5\nnot six numbers\n0.2 -1.4")
    assert goals.poll() == [0.1, -1.5, 1.6, 1.2, 0.3, 0.5] and not goals.done, "half a line must wait for its end"
    os.write(write_end, b" 1.5 1.1 0.2 0.4\n")
    assert goals.poll() == [0.2, -1.4, 1.5, 1.1, 0.2, 0.4]
    os.close(write_end)
    goals.poll()
    assert goals.done, "the simulator closing its end must count as Done"
    read_end, write_end = os.pipe()
    goals = D.Goals(os.fdopen(read_end, "rb", buffering=0))
    os.write(write_end, b"q\n")
    goals.poll()
    assert goals.done
    print("\nK. Reading poses, a half line, rubbish, 'q' and a closed pipe: all handled.")

    # What went wrong on the real arm on Dec 6: the elbow, lifting the forearm, managed 14 degrees/s.
    elbow = JOINTS.index("elbow_flex")
    out = [REST[0], REST[1], 900, REST[3], REST[4], REST[5]]  # elbow opened right out
    bus, code, clock, _ = run("N. Elbow that can only manage 14 degrees/s", REST, [(1.0, out)], quit_at=20.0, weak=(elbow, 14))
    ahead = max(abs(goal[elbow] - at[elbow]) for goal, (_, at) in zip(bus.sent, bus.readings[2:])) / DEG
    print(f"    furthest the goal got ahead of the elbow: {ahead:.1f} deg; whole run {clock.t:.0f} s")
    print(f"    let go {T.off_rest(bus)} ticks from rest")
    assert code == 0 and T.off_rest(bus) <= D.SETTLE_TICKS, "a slow joint must be waited for, not given up on"
    assert ahead < 15, "the goal ran ahead of the arm"

    bus, code, clock, text = run("O. Elbow frozen for 4 s on the way back, then free", REST, [(1.0, out)], quit_at=6.0,
                                 weak=(elbow, 120), frozen=(8.0, 12.0))
    assert "Slow getting back" in text and code == 0 and T.off_rest(bus) <= D.SETTLE_TICKS, "must rest the motors and try again"

    bus, code, clock, text = run("P. Elbow frozen for good on the way back", REST, [(1.0, out)], quit_at=6.0,
                                 weak=(elbow, 120), frozen=(8.0, 1e9))
    assert code == 1 and text.count("Slow getting back") == D.RETURN_TRIES - 1 and "Letting go" in text
    assert T.off_rest(bus) > 50, "this case is meant to end away from rest"

    bus, code, clock, _ = run("Q. Supply sagging to 4.0 V for a second while moving", REST, [(1.0, up)], quit_at=9.0,
                              sag=(2.0, 3.0))
    during = [pose for pose, (at, _) in zip(bus.sent, bus.readings[2:]) if 2.1 <= at < 2.9]
    print(f"    goals sent during the sag: {len(during)}, all the same: {len({tuple(p) for p in during}) == 1}")
    assert code == 0 and T.off_rest(bus) <= 2 and len({tuple(p) for p in during}) == 1, "the goal must wait while the supply is low"

    # The simulator quits while the motors are on: its end of the output pipe
    # closes, so every print fails from then on. The arm must still be put away.
    class Gone:
        def write(self, text):
            raise BrokenPipeError("the simulator has gone")

        def flush(self):
            raise BrokenPipeError("the simulator has gone")

    clock = T.Clock()
    bus = T.FakeBus(clock, REST)
    P.time, P.socket = clock, T.FakeSocket()
    with contextlib.redirect_stdout(D.Quiet(Gone())), contextlib.redirect_stderr(D.Quiet(Gone())):
        code = D.drive(bus, CAL, Script(clock, [(1.0, up)], quit_at=5.0))
    assert code == 0 and not bus.torque and T.off_rest(bus) <= 2, "the arm was not put away after the simulator went"
    try:
        with contextlib.redirect_stdout(Gone()):
            D.drive(T.FakeBus(T.Clock(), REST), CAL, Script(T.Clock(), [], quit_at=0.5))
        raise AssertionError("this check is not testing anything: printing to a closed pipe did not fail")
    except BrokenPipeError:
        pass
    print("\nL. Simulator gone while the motors are on: the arm still goes back to rest and lets go.")

    # With a log, the session leaves a record of goals, measured positions and voltage, and of a failure.
    clock = T.Clock()
    bus = T.FakeBus(clock, REST, wall=(LIFT, 1300))
    P.time, P.socket = clock, T.FakeSocket()
    log = io.StringIO()
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        code = D.drive(bus, CAL, Script(clock, [(1.0, up)], quit_at=None), log=log)
    written = log.getvalue()
    assert code == 1 and "goal [" in written and "measured [" in written and "FAILED with Blocked" in written, written
    print(f"\nM. The log records the arm once a second and the moment a joint was blocked ({len(written.splitlines())} lines).")

    print("\nAll simulated-arm checks passed.")


if __name__ == "__main__":
    main()
