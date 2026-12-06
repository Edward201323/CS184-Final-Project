#!/usr/bin/env python3
"""Check play_on_arm.py against a simulated arm. Needs no hardware and takes a few seconds.

    python streamer/test_play_on_arm.py
"""

import builtins
import contextlib
import io
import json
import math
import random
import signal

import play_on_arm as P
from stream_angles import CALIBRATION, HOST, JOINTS, PORT, parse_sample

CAL = json.loads(CALIBRATION.read_text())
DEG = P.TICKS_PER_DEGREE
REST = [2079, 870, 3034, 2857, 3030, 2221]  # ticks, as read from the real arm at rest (2026-12-05 21:25)
LIFT = JOINTS.index("shoulder_lift")
EPOCH = 1_800_000_000.0  # Unix time at which the simulated clock starts


class Clock:
    """Stands in for the time module, so a test runs as fast as the code can loop."""

    def __init__(self):
        self.t = 0.0
        self.events = []  # (time, function) pairs to call once the clock passes them

    def perf_counter(self):
        return self.t

    def time(self):
        return EPOCH + self.t

    def sleep(self, seconds):
        self.t += seconds
        for event in [e for e in self.events if e[0] <= self.t]:
            self.events.remove(event)
            event[1]()


class FakeSocket:
    """Stands in for the socket module: keeps every datagram instead of sending it.

    With `broken`, every send fails, as if the network were down.
    """

    AF_INET = SOCK_DGRAM = None

    def __init__(self, broken=False):
        self.broken = broken
        self.datagrams = []  # (bytes, address) pairs

    def socket(self, family, kind):
        return self

    def setblocking(self, flag):
        assert not flag, "a blocking send could hold up the control loop"

    def sendto(self, data, address):
        if self.broken:
            raise OSError("Network is down")
        self.datagrams.append((data, address))


class FakeBus:
    """Six servos that chase their goals at up to 250 degrees/s while torque is on.

    `wall` is (joint index, highest tick it can reach). With `wall_from`, a
    clock time, the wall is only there from then on; with `wall_until`, a
    function, only until that function says so.
    `silent` is a (from, to) span of clock time in which nothing answers.
    `reboot_at` is a time at which every servo restarts, as in a power dip:
    torque goes off and stays off.
    """

    def __init__(self, clock, start, wall=None, silent=None, reboot_at=None):
        self.clock = clock
        self.position = [float(x) for x in start]
        self.goal = [None] * 6
        self.stiff = set()  # joints with torque on
        self.torque_ever = self.rebooted = False
        self.updated = 0.0
        self.wall = wall  # (joint index, highest tick it can reach), or None
        self.wall_from, self.wall_until = 0.0, None
        self.silent, self.reboot_at = silent, reboot_at
        self.sent = []  # every pose commanded with sync_write
        self.readings = []  # (clock time, ticks) for every position reading that was answered
        self.goals_after_reboot = 0
        self.released_at = None

    @property
    def torque(self):
        return bool(self.stiff)

    def _advance(self):
        dt, self.updated = self.clock.t - self.updated, self.clock.t
        if self.reboot_at is not None and self.clock.t >= self.reboot_at and not self.rebooted:
            self.rebooted = True
            self.stiff.clear()
            self.released_at = [round(p) for p in self.position]
        for i in self.stiff:
            cap = 250 * DEG * dt
            self.position[i] += max(-cap, min(cap, (self.goal[i] - self.position[i]) * min(1, 25 * dt)))
            if self.wall and self.wall[0] == i and self.clock.t >= self.wall_from and not (self.wall_until and self.wall_until()):
                self.position[i] = min(self.position[i], self.wall[1])

    def _answer(self):
        self._advance()
        if self.silent and self.silent[0] <= self.clock.t < self.silent[1]:
            self.clock.sleep(0.05)  # the time a real read spends waiting for a reply
            raise ConnectionError("There is no status packet!")

    def sync_read(self, name, normalize=True, num_retry=0):
        self._answer()
        if name == "Operating_Mode":
            return dict.fromkeys(JOINTS, 0)
        if name == "Present_Voltage":
            return dict.fromkeys(JOINTS, 46 if self.stiff else 49)
        if name == "Torque_Enable":
            return {joint: int(i in self.stiff) for i, joint in enumerate(JOINTS)}
        assert name == "Present_Position"
        self.readings.append((self.clock.t, [round(p) for p in self.position]))
        return dict(zip(JOINTS, self.readings[-1][1]))

    def write(self, name, joint, value, normalize=True, num_retry=0):
        assert name == "Goal_Position"
        self._answer()
        self.goal[JOINTS.index(joint)] = value

    def sync_write(self, name, values, normalize=True, num_retry=0):
        assert name == "Goal_Position"
        self._advance()  # a sync write gets no reply, so it cannot tell that nobody is listening
        if self.rebooted:
            self.goals_after_reboot += 1
            return
        assert self.torque
        for joint, value in values.items():
            assert CAL[joint]["range_min"] <= value <= CAL[joint]["range_max"], (joint, value)
        self.goal = [values[joint] for joint in JOINTS]
        self.sent.append(list(self.goal))

    def enable_torque(self, num_retry=0):
        self._answer()
        assert self.goal == [round(p) for p in self.position], "the arm would jump when torque comes on"
        self.stiff = set(range(6))
        self.torque_ever = True

    def disable_torque(self, joint, num_retry=0):
        self._answer()
        if self.stiff and len(self.stiff) == 6:
            self.released_at = [round(p) for p in self.position]
        self.stiff.discard(JOINTS.index(joint))

    def disconnect(self, disable_torque=True):
        assert not disable_torque, "release() must switch torque off itself, servo by servo"
        if self.released_at is None:
            self.released_at = [round(p) for p in self.position]


def angles(ticks):
    """Servo positions as the recorder would have written them."""
    values = []
    for joint, t in zip(JOINTS, ticks):
        low, high = CAL[joint]["range_min"], CAL[joint]["range_max"]
        if joint == "gripper":
            values.append((t - low) / (high - low))
        else:
            values.append(math.radians((t - (low + high) / 2) * 360 / 4095))
    return values


def recording(start, seconds=8.0, flick=False, come_back=False):
    """Sweep every joint away from `start`; optionally flick one at 300 degrees/s or fold back at the end."""
    samples = []
    for k in range(int(seconds * 120)):
        t = k / 120
        s = (1 - math.cos(math.pi * min(t / 3, 1))) / 2
        if come_back and t > seconds - 3:
            s = (1 - math.cos(math.pi * (seconds - t) / 3)) / 2
        pose = [
            start[0] + 500 * s * math.sin(t),
            start[1] + 900 * s,
            start[2] - 1100 * s,
            start[3] - 700 * s,
            start[4] + 600 * s * math.sin(2 * t),
            start[5] + 1000 * s,
        ]
        if flick:
            pose[0] = min(pose[0] + min(max(t - 5, 0), 0.3) * 300 * DEG, 3300)
        samples.append((1000.0 + t, angles(pose)))
    return samples


def check_datagrams(bus):
    """Every position the arm reported must have gone to the socket, in order, in the streamer's format."""
    assert len(bus.datagrams) == len(bus.readings), "not one datagram per position reading"
    for number, ((data, address), (read_at, ticks)) in enumerate(zip(bus.datagrams, bus.readings)):
        assert address == (HOST, PORT)
        seq, t, values = parse_sample(data.decode())
        assert seq == number, "seq must count up from 0"
        assert abs(t - (EPOCH + read_at)) < 1e-5, "the timestamp must be the moment the read started"
        for joint, sent, measured in zip(JOINTS, values, angles(ticks)):
            assert abs(sent - measured) <= 1e-5, (joint, sent, measured)  # 1e-5 rad is 0.007 encoder ticks


def run(name, start, samples, speed=1, wall=None, ctrl_c_at=(), silent=None, reboot_at=None, stays_stiff=False,
        broken_socket=False, from_anywhere=False, wall_from=0.0, wall_until=None):
    """Play `samples` on a simulated arm. `wall_until` is a phrase: the wall goes once the script has printed it."""
    clock = Clock()
    bus = FakeBus(clock, start, wall, silent, reboot_at)
    bus.wall_from = wall_from
    P.time = clock
    P.socket = wire = FakeSocket(broken_socket)  # so no test sends anything to a simulator that is running
    bus.datagrams = wire.datagrams
    builtins.input = lambda prompt="": ""
    for t in ctrl_c_at:
        clock.events.append((t, lambda: signal.raise_signal(signal.SIGINT)))
    output = io.StringIO()
    if wall_until:
        bus.wall_until = lambda: wall_until in output.getvalue()
    with contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
        code = P.play(bus, CAL, samples, speed, from_anywhere=from_anywhere)
    bus.output = output.getvalue()
    assert signal.getsignal(signal.SIGINT) is signal.default_int_handler, "Ctrl-C handler not restored"
    assert bus.torque == stays_stiff, "torque left on"
    if not broken_socket:
        check_datagrams(bus)
    print(f"\n{name}: exit {code}, {clock.t:.1f} s")
    print("    | " + output.getvalue().strip().replace("\n", "\n    | "))
    return bus, code, clock


def steps_of(poses):
    return [P.farthest(a, b) for a, b in zip(poses, poses[1:])]


def off_rest(bus):
    return P.farthest(bus.released_at, REST)


def speed_of(step):
    return step / DEG * P.CONTROL_HZ


def main():
    rec = recording(REST, flick=True)
    targets = [P.to_ticks(values, CAL) for _, values in rec]
    track = P.build_track(REST, targets, [t - rec[0][0] for t, _ in rec], 1)
    glide = len(P.build_track(REST, targets[:1], [0], 1)) - 2  # steps spent reaching the first recorded pose

    # The conversion used for the socket must undo the one used to drive the arm.
    spin = random.Random(184)
    for _ in range(2000):
        ticks = [
            spin.randint(CAL[joint]["range_min"] + P.MARGIN_TICKS, CAL[joint]["range_max"] - P.MARGIN_TICKS)
            for joint in JOINTS
        ]
        assert P.to_ticks(P.to_angles(ticks, CAL), CAL) == ticks
        assert P.to_angles(ticks, CAL) == angles(ticks)

    bus, code, clock = run("A. Whole recording, ending far from rest", REST, rec)
    out = len(track) - 1
    whole_run = bus.sent
    seconds = bus.readings[-1][0] - bus.readings[0][0]
    print(f"    {len(bus.datagrams)} datagrams, one per position reading ({len(bus.datagrams) / seconds:.0f} per second),"
          " each matching the simulated arm's position at that moment")
    assert len(bus.datagrams) > out, "at least one datagram per control step"
    assert code == 0 and off_rest(bus) <= 2
    assert bus.sent[:out] == track[1:], "the arm was not sent the planned track"
    outward, back = steps_of(bus.sent[:out]), [s for s in steps_of(bus.sent[out:]) if s]
    print(f"    outward peak {speed_of(max(outward)):.0f} deg/s, way home {len(back) / 60:.1f} s at up to"
          f" {speed_of(max(back)):.0f} deg/s, arriving at {speed_of(max(back[-5:])):.0f} deg/s,"
          f" let go {off_rest(bus)} ticks from rest")
    assert max(outward) <= P.step_for(P.PLAY_SPEED) and max(back) <= P.step_for(P.RETURN_SPEED)
    assert max(back[-5:]) <= P.step_for(P.ARRIVE_SPEED + 6)
    error = max(
        abs(a - b)
        for k, pose in enumerate(bus.sent[glide : glide + 270])  # 4.5 s, before the flick
        for a, b in zip(pose, targets[min(len(targets) - 1, k * 2)])
    )
    print(f"    goals stay within {error / DEG:.1f} deg of the recording where it is slower than the cap")
    assert error <= 3 * DEG

    bus, code, clock = run("B. Recording that ends back at rest", REST, recording(REST, come_back=True))
    assert code == 0 and off_rest(bus) <= 2 and clock.t < 9.5, "should not retrace the whole recording"

    bus, code, clock = run("C. Ctrl-C after 4 s", REST, rec, ctrl_c_at=[4.0])
    assert code == 1 and off_rest(bus) <= 2
    assert max(steps_of(bus.sent)) <= P.step_for(P.PLAY_SPEED) + 3 * DEG
    # Stopped early, it folds straight to rest: it must not play the recording backwards to get there.
    played = next(k for k, pose in enumerate(bus.sent) if pose != track[k + 1])  # goals sent before it stopped
    home = bus.sent[played:]
    arrived = next(k for k, pose in enumerate(home) if pose == REST)
    turns = [
        joint
        for k, joint in enumerate(JOINTS)
        if len({P.side(b[k], a[k]) for a, b in zip(home, home[1:])} - {0}) > 1
    ]
    print(f"    stopped {played / 60:.1f} s in; straight home in {arrived / 60:.1f} s at up to {speed_of(max(steps_of(home))):.0f} deg/s")
    assert "Stopping early" in bus.output and "Back at rest." in bus.output
    assert not turns, f"{turns} turned round on the way home: it is retracing the recording"
    assert max(steps_of(home)) <= P.step_for(P.FOLD_SPEED) + 1, "went home too fast"
    assert arrived / 60 < 6, "took too long to get home"

    bus, code, clock = run("D. Ctrl-C after 4 s and again at 4.5 s", REST, rec, ctrl_c_at=[4.0, 4.5])
    assert code == 1 and clock.t < 4.6 and off_rest(bus) > 50, "second Ctrl-C must let go at once"

    bus, code, clock = run("E. Shoulder lift blocked at tick 1300", REST, rec, wall=(LIFT, 1300))
    assert code == 1 and off_rest(bus) <= 2
    lift = [pose[LIFT] for pose in bus.sent]
    peak = lift.index(max(lift))
    print(f"    lift goal got to {lift[peak]} before it was called blocked; highest goal after that: {max(lift[peak + 1:])}")
    assert max(lift[peak + 1 :]) <= 1300, "pushed into the obstacle again on the way home"

    bus, code, clock = run("F. Arm not at rest when started", [2046, 1500, 2500, 2800, 2010, 2045], rec)
    assert code == 1 and not bus.torque_ever, "must refuse before switching torque on"

    far = recording([2400, 1700, 2000, 2000, 2010, 2045])
    bus, code, clock = run("G. Recording that starts far from rest, half speed", REST, far, speed=0.5)
    glide = len(P.build_track(REST, [P.to_ticks(far[0][1], CAL)], [0], 1)) - 2
    peak = speed_of(max(steps_of(bus.sent[:glide])))
    print(f"    reaches the start in {glide / 60:.1f} s, peak {peak:.0f} deg/s")
    assert code == 0 and off_rest(bus) <= 2 and peak <= P.GLIDE_SPEED + 3

    still = [(t / 120, angles(REST)) for t in range(600)]
    bus, code, clock = run("H. Recording in which the arm never moves", REST, still)
    assert code == 0 and off_rest(bus) <= 2 and max(steps_of(bus.sent)) <= P.MARGIN_TICKS

    bus, code, clock = run("I. Servos silent from 3.0 s to 3.4 s, still holding", REST, rec, silent=(3.0, 3.4))
    assert code == 1 and off_rest(bus) <= 2, "a short dropout must not drop the arm"

    bus, code, clock = run("J. Power dip at 3.0 s: servos restart", REST, rec, silent=(3.0, 3.6), reboot_at=3.0)
    assert code == 1 and bus.rebooted and bus.goals_after_reboot <= 1, "goals sent to servos that had restarted"

    bus, code, clock = run("K. Servos silent from 3.0 s on", REST, rec, silent=(3.0, 1e9), stays_stiff=True)
    assert code == 1 and clock.t < 3.0 + P.CONTACT_SECONDS + P.RELEASE_SECONDS + 2

    bus, code, clock = run("L. Whole recording again, with every socket send failing", REST, rec, broken_socket=True)
    assert code == 0 and off_rest(bus) <= 2 and not bus.datagrams
    assert bus.sent == whole_run, "a failing socket changed what the arm was sent"

    # With from_anywhere, an arm that is not at rest is folded there first instead of being refused.
    lying = [2046, 1500, 2500, 2800, 2010, 2045]
    rest = P.rest_pose(CAL)
    bus, code, clock = run("M. Arm not at rest, told to start from anywhere", lying, recording(REST, come_back=True),
                           from_anywhere=True)
    arrived = next(k for k, pose in enumerate(bus.sent) if pose == rest)
    folding = steps_of([lying] + bus.sent[: arrived + 1])
    print(f"    folded to rest in {arrived / 60:.1f} s at up to {speed_of(max(folding)):.0f} deg/s; let go"
          f" {P.farthest(bus.released_at, rest)} ticks from rest")
    assert code == 0 and "Folding it there first" in bus.output
    assert max(folding) <= P.step_for(P.FOLD_SPEED) + 1, "folded to rest too fast"
    assert P.farthest(bus.released_at, rest) <= P.SETTLE_TICKS + 2, "must end at rest, not where it was lying"

    # Started by the simulator's menu, it also says twice a second what the supply voltage is and how far it has got.
    P.LIVE = True
    bus, code, clock = run("N. Whole recording again, reporting to the menu", REST, rec)
    P.LIVE = False
    said = [line.split() for line in bus.output.splitlines()]
    volts = [words for words in said if words[:1] == ["SUPPLY"]]
    places = [(float(words[1]), float(words[2])) for words in said if words[:1] == ["AT"]]
    length = rec[-1][0] - rec[0][0]
    print(f"    {len(volts)} voltage lines; place in the recording went {places[0][0]:.2f} to {places[-1][0]:.2f} of {length:.2f} s")
    assert code == 0 and bus.sent == whole_run, "reporting changed what the arm was sent"
    assert len(volts) >= clock.t and all(len(words) == 3 and float(words[1]) > 0 for words in volts)
    assert places == sorted(places) and places[0][0] < 0.6 and all(total == round(length, 2) for _, total in places)
    assert length - places[-1][0] < 1, "the last place reported should be near the end of the recording"

    # Stopped early with something in the straight way home: after three tries it goes back the way it came.
    ELBOW = JOINTS.index("elbow_flex")
    bus, code, clock = run("O. Ctrl-C after 4 s, and the straight way to rest is shut", REST, rec, ctrl_c_at=[4.0],
                           wall=(ELBOW, 2000), wall_from=3.5, wall_until="the way it came instead")
    assert code == 1 and off_rest(bus) <= 2, "must still get back to rest"
    assert bus.output.count("Slow going back to rest") == P.RETURN_TRIES - 1, "should try the straight way three times"
    assert "Could not go straight back to rest" in bus.output and "Back at rest." in bus.output
    retraced = bus.sent[next(k for k, pose in enumerate(bus.sent) if pose != track[k + 1]):]
    assert len({P.side(b[0], a[0]) for a, b in zip(retraced, retraced[1:])} - {0}) > 1, "should have retraced the recording"

    # The same, with the way it came shut too: nothing else to try, so it says so and lets go.
    bus, code, clock = run("P. Ctrl-C after 4 s, and every way to rest is shut", REST, rec, ctrl_c_at=[4.0],
                           wall=(ELBOW, 2000), wall_from=3.5)
    assert code == 1 and off_rest(bus) > 50 and "Could not get back to rest" in bus.output
    assert "Back at rest." not in bus.output, "must not say it is at rest when it is not"

    print("\nAll simulated-arm checks passed.")


if __name__ == "__main__":
    main()
