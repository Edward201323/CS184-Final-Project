#!/usr/bin/env python3
"""Play a recording back on the real SO-101 leader arm, then fold it back to rest.

    streamer/play_on_arm.py                # the newest recording in streamer/recordings/
    streamer/play_on_arm.py wave           # streamer/recordings/wave.txt
    streamer/play_on_arm.py wave --speed 0.5

This DRIVES the servos. Start with the arm folded in its rest position, the
space around it clear, and your hands off. The arm moves slowly to where the
recording starts, plays it, then goes back to rest the way it came and only
then lets go, so it never drops.

Ctrl-C at any time sends it back to rest early. A second Ctrl-C lets go of
the arm at once, wherever it is; use that if something is being squeezed. It
also heads back by itself if a joint cannot follow, which means something is
in its way.

Every position it reads from the arm is also sent to the streamer's socket, so
the simulator shows where the arm really is while it plays. Nothing has to be
listening.
"""

import argparse
import bisect
import math
import pathlib
import signal
import socket
import sys
import time

from stream_angles import HOST, JOINTS, PORT, RECORDINGS, find_port, format_sample, load_session, open_bus

TICKS_PER_DEGREE = 4096 / 360
CONTROL_HZ = 60  # goal updates per second
PLAY_SPEED = 120  # degrees/s cap on every joint during playback; faster recorded motion is smoothed
GLIDE_SPEED = 45  # peak degrees/s while moving to where the recording starts
RETURN_SPEED = 60  # degrees/s cap on the way back to rest
ARRIVE_SPEED = 10  # degrees/s for the last stretch into the rest position
MARGIN_TICKS = 20  # keep recorded goals this far inside each joint's calibrated limits
REST_TICKS = round(6 * TICKS_PER_DEGREE)  # how close to its end stop counts as resting
FAR_START_TICKS = round(15 * TICKS_PER_DEGREE)  # a recording starting further off than this needs a yes first
SHORTCUT_TICKS =round(2 * TICKS_PER_DEGREE)  # close enough to an earlier pose to go straight to it
MAX_LAG_TICKS = round(15 * TICKS_PER_DEGREE)  # further behind its goal than this ...
MAX_LAG_STEPS = CONTROL_HZ // 4  # ... for this many control steps in a row means blocked
CONTACT_SECONDS = 2  # how long to wait for servos that stopped answering before giving up on them
RELEASE_SECONDS = 3  # how long to keep trying to switch torque off at the end
LOW_VOLTS = 4.0  # the servos' own low-voltage limit (their Min_Voltage_Limit setting)
POSITION_MODE = 0
RETRIES = 3


class Blocked(Exception):
    """A joint could not follow its goal."""


class Restarted(Exception):
    """The servos rebooted mid-move, so they are no longer holding the arm."""


class StopRequests:
    """Counts Ctrl-C presses, so the control loop reacts between packets, never in the middle of one."""

    presses = 0

    def __call__(self, signum, frame) -> None:
        self.presses += 1


def to_ticks(values: list[float], calibration: dict) -> list[int]:
    """Turn one recorded sample into servo positions, kept just inside each joint's calibrated range."""
    pose = []
    for name, value in zip(JOINTS, values):
        low, high = calibration[name]["range_min"], calibration[name]["range_max"]
        if name == "gripper":
            ticks = low + value * (high - low)
        else:
            ticks = (low + high) / 2 + math.degrees(value) * 4095 / 360  # inverse of LeRobot's degrees
        pose.append(round(min(max(ticks, low + MARGIN_TICKS), high - MARGIN_TICKS)))
    return pose


def to_angles(ticks: list[int], calibration: dict) -> list[float]:
    """Turn servo positions into what the streamer sends: radians from mid-travel, and the gripper as 0-1.

    The inverse of to_ticks(), apart from its margin.
    """
    values = []
    for name, position in zip(JOINTS, ticks):
        low, high = calibration[name]["range_min"], calibration[name]["range_max"]
        if name == "gripper":
            values.append((position - low) / (high - low))
        else:
            values.append(math.radians((position - (low + high) / 2) * 360 / 4095))
    return values


def toward(pose: list[int], target: list[int], max_step: int) -> list[int]:
    """Move every joint of `pose` at most `max_step` ticks closer to `target`."""
    return [p + min(max(t - p, -max_step), max_step) for p, t in zip(pose, target)]


def step_for(speed: float) -> int:
    """Ticks per control step for a joint speed in degrees per second."""
    return max(1, round(speed * TICKS_PER_DEGREE / CONTROL_HZ))


def farthest(a: list[int], b: list[int]) -> int:
    return max(abs(x - y) for x, y in zip(a, b))


def build_track(home: list[int], targets: list[list[int]], offsets: list[float], speed: float) -> list[list[int]]:
    """List every pose the arm will be sent, one per control step.

    The track starts at `home`, eases to the first recorded pose, then follows
    the recording. Going back to rest retraces it in reverse.
    """
    glide_seconds = farthest(home, targets[0]) / TICKS_PER_DEGREE * (math.pi / 2) / GLIDE_SPEED
    steps = max(1, math.ceil(glide_seconds * CONTROL_HZ))
    track = [home]
    for step in range(1, steps + 1):
        eased = (1 - math.cos(math.pi * step / steps)) / 2
        track.append([round(h + (t - h) * eased) for h, t in zip(home, targets[0])])

    step = 0
    while True:
        t = step / CONTROL_HZ * speed
        target = targets[max(0, bisect.bisect_right(offsets, t) - 1)]
        track.append(toward(track[-1], target, step_for(PLAY_SPEED)))
        if t >= offsets[-1] and track[-1] == target:
            return track
        step += 1


class Driver:
    """Sends poses to the arm at CONTROL_HZ and notices when a joint cannot follow.

    Every position it reads is also sent to the simulator's socket.
    """

    def __init__(self, bus, calibration: dict, udp_port: int = PORT) -> None:
        self.bus = bus
        self.calibration = calibration
        self.steps_behind = 0
        self.next_step = time.perf_counter()
        self.idle_volts = self.lowest_volts = None
        self.target = (HOST, udp_port)
        self.seq = 0
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setblocking(False)  # a send must never hold up the control loop
        except OSError:
            self.sock = None  # the arm plays the same with nobody watching

    def read(self) -> list[int]:
        t = time.time()  # stamped before the read, as the streamer does
        reading = self.bus.sync_read("Present_Position", normalize=False, num_retry=RETRIES)
        ticks = [int(reading[name]) for name in JOINTS]
        self.show(t, ticks)
        return ticks

    def show(self, t: float, ticks: list[int]) -> None:
        """Send one measured pose to the simulator, in the streamer's format.

        These are the positions the arm reported, not the goals it was sent,
        so a joint that lags shows up as it really is. Whether anything is
        listening, or the send fails, makes no difference to the arm.
        """
        if self.sock is None:
            return
        try:
            line = format_sample(self.seq, t, to_angles(ticks, self.calibration))
            self.sock.sendto(line.encode(), self.target)
        except OSError:
            pass
        self.seq += 1  # also after a failed send, so the gap shows as a lost sample

    def read_volts(self) -> float:
        """The lowest supply voltage any servo reports right now. Keeps the lowest ever seen."""
        reading = self.bus.sync_read("Present_Voltage", normalize=False, num_retry=RETRIES)
        volts = min(reading.values()) / 10
        self.lowest_volts = volts if self.lowest_volts is None else min(self.lowest_volts, volts)
        return volts

    def wait_for_contact(self) -> None:
        """After the servos stop answering: wait for them, then check they are still holding the arm.

        Raises ConnectionError if they stay silent, and Restarted if they answer
        with torque off. Nothing is sent to them here: a goal written to a
        servo that has just rebooted would make it jump.
        """
        deadline = time.perf_counter() + CONTACT_SECONDS
        while True:
            try:
                torque = self.bus.sync_read("Torque_Enable", normalize=False, num_retry=RETRIES)
                break
            except ConnectionError:
                if time.perf_counter() >= deadline:
                    raise
                time.sleep(0.1)
        if not all(torque.values()):
            raise Restarted
        self.next_step = time.perf_counter()

    def send(self, pose: list[int]) -> None:
        """Command one pose, wait out the control step, then check the arm followed."""
        self.bus.sync_write("Goal_Position", dict(zip(JOINTS, pose)), normalize=False, num_retry=RETRIES)
        self.next_step += 1 / CONTROL_HZ
        delay = self.next_step - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        else:
            self.next_step = time.perf_counter()
        lag, joint = max((abs(a - p), name) for a, p, name in zip(self.read(), pose, JOINTS))
        self.read_volts()
        self.steps_behind = self.steps_behind + 1 if lag > MAX_LAG_TICKS else 0
        if self.steps_behind >= MAX_LAG_STEPS:
            self.steps_behind = 0
            raise Blocked(f"{joint} is {lag / TICKS_PER_DEGREE:.0f} degrees behind its goal")


def side(value: int, reference: int) -> int:
    """+1 if `value` is above `reference`, -1 if below, 0 if equal."""
    return (value > reference) - (value < reference)


def go_home(driver: Driver, track: list[list[int]], index: int, stop: StopRequests) -> None:
    """Retrace `track` backwards from `index` to its first pose, slowing down on arrival.

    Going back the way it came keeps the arm on a path that is known to be
    clear. A second Ctrl-C raises KeyboardInterrupt.
    """
    home = track[0]
    start = pose = driver.read()  # where the arm really is, which may be behind where it was sent
    driver.steps_behind = 0
    # If the arm is already next to an earlier pose (a recording that ends back
    # at rest, say), go straight there instead of retracing everything between.
    near = [i for i in range(index + 1) if farthest(track[i], start) <= SHORTCUT_TICKS]
    if near:
        index = near[0]
    # A joint that fell behind, or was blocked, must not be pushed further on.
    # Each joint is held where it is until the retrace comes back to it.
    ahead = [side(t, s) for t, s in zip(track[index], start)]

    def aim(i: int) -> list[int]:
        """Pose `i` of the track, with every joint that is still held kept where the arm is."""
        if i == 0:
            return home
        return [s if a and side(t, s) == a else t for t, s, a in zip(track[i], start, ahead)]

    steps = 0
    while index > 0 or pose != home:
        if stop.presses >= 2:
            raise KeyboardInterrupt
        steps += 1
        degrees_left = farthest(pose, home) / TICKS_PER_DEGREE
        ease_in = min(1, steps / (CONTROL_HZ / 2))  # half a second to get up to speed
        max_step = step_for(min(RETURN_SPEED, ARRIVE_SPEED + 2 * degrees_left) * ease_in)
        # Head for the previous pose once this one is reached, and skip every
        # pose already within reach, so pauses in the recording take no time.
        while index > 0 and (pose == aim(index) or farthest(aim(index - 1), pose) <= max_step):
            index -= 1
            ahead = [a if side(t, s) == a else 0 for t, s, a in zip(track[index], start, ahead)]
        pose = toward(pose, aim(index), max_step)
        driver.send(pose)
    for _ in range(CONTROL_HZ // 3):  # let it settle before torque comes off
        driver.send(home)


def release(bus) -> None:
    """Switch torque off on every servo and close the port, saying so if any servo did not confirm."""
    stiff = list(JOINTS)
    deadline = time.perf_counter() + RELEASE_SECONDS
    while True:
        # One servo at a time, so one that is not answering does not keep the others stiff.
        for joint in list(stiff):
            try:
                bus.disable_torque(joint, num_retry=RETRIES)
                stiff.remove(joint)
            except Exception:
                pass
        if not stiff or time.perf_counter() >= deadline:
            break
        time.sleep(0.2)
    try:
        bus.disconnect(disable_torque=False)
    except Exception:
        pass  # the port is already gone
    if stiff:
        print(
            f"Could not confirm that torque is off on: {', '.join(stiff)}.\n"
            "If the arm is stiff, unplug its power supply.",
            file=sys.stderr,
        )
    else:
        print("Torque is off; the arm is free to move by hand.")


def play(bus, calibration: dict, samples: list[tuple[float, list[float]]], speed: float, udp_port: int = PORT) -> int:
    """Drive the arm through `samples` and back to rest. Returns 0 only if the whole recording played."""
    stop = StopRequests()
    old_handler = signal.getsignal(signal.SIGINT)
    torque_on = False
    driver = None
    try:
        modes = bus.sync_read("Operating_Mode", normalize=False, num_retry=RETRIES)
        if any(mode != POSITION_MODE for mode in modes.values()):
            print("The servos are not in position mode. Run servo-check/calibrate_leader.py first.", file=sys.stderr)
            return 1

        print("Fold the arm into its rest position, clear the space around it, and keep your hands off.")
        input("Press Enter to start (Ctrl-C sends it back to rest; Ctrl-C twice lets go at once)... ")

        driver = Driver(bus, calibration, udp_port)
        home = driver.read()
        driver.idle_volts = driver.read_volts()
        lift, elbow = JOINTS.index("shoulder_lift"), JOINTS.index("elbow_flex")
        if (
            home[lift] - calibration["shoulder_lift"]["range_min"] > REST_TICKS
            or calibration["elbow_flex"]["range_max"] - home[elbow] > REST_TICKS
        ):
            print(
                "The arm is not in its rest position, so there is nowhere safe to let go of it afterwards.\n"
                "Fold it all the way down (shoulder back, elbow closed) and run this again.",
                file=sys.stderr,
            )
            return 1

        first_t = samples[0][0]
        offsets = [t - first_t for t, _ in samples]
        targets = [to_ticks(values, calibration) for _, values in samples]
        track = build_track(home, targets, offsets, speed)
        # Getting to a far-off first pose is the one move nobody made by hand, so ask first.
        apart = {
            joint: (target - position) / TICKS_PER_DEGREE
            for joint, position, target in zip(JOINTS, home, targets[0])
            if abs(target - position) > FAR_START_TICKS
        }
        if apart:
            print("The recording starts with the arm in a different pose from the one it is in now:")
            for joint, degrees in apart.items():
                print(f"  {joint} has to turn {abs(degrees):.0f} degrees")
            print("The arm will move there slowly first. To avoid that, cancel and set those joints by hand.")
            input("Press Enter to go ahead, or Ctrl-C to cancel... ")
        print(f"Playing {offsets[-1] / speed:.1f} s of recording.")

        # A servo jumps to its stored goal the moment torque comes on, so make
        # that goal the position it is already in.
        for joint, position in zip(JOINTS, home):
            bus.write("Goal_Position", joint, position, normalize=False, num_retry=RETRIES)
        signal.signal(signal.SIGINT, stop)
        torque_on = True
        bus.enable_torque(num_retry=RETRIES)

        sent = 0  # index of the last pose the arm was sent
        try:
            for index in range(1, len(track)):
                if stop.presses:
                    print("\nStopping early.")
                    break
                driver.send(track[index])
                sent = index
        except Blocked as error:
            print(f"\nStopped: {error}. Something may be in its way.", file=sys.stderr)
        except ConnectionError:
            print(f"\nStopped: the servos stopped answering {sent / CONTROL_HZ:.1f} s in.", file=sys.stderr)
            driver.wait_for_contact()
            print("They are answering again and still holding the arm.")
        finished = sent == len(track) - 1

        print("Going back to rest...")
        for tries_left in (2, 1, 0):
            try:
                go_home(driver, track, sent, stop)
                break
            except ConnectionError:
                if not tries_left:
                    raise
                driver.wait_for_contact()  # a dropout on the way back: carry on if they still hold the arm
        print("Back at rest.")
        return 0 if finished else 1
    except KeyboardInterrupt:
        print("\nLetting go of the arm now." if torque_on else "\nCancelled; the arm was not moved.")
        return 1
    except Restarted:
        print(
            "\nThe servos restarted in the middle of the move, which makes them let go of the arm.\n"
            "That is what a dip in their supply voltage does: the power supply could not deliver\n"
            "what the motors were drawing.",
            file=sys.stderr,
        )
        return 1
    except Blocked as error:
        print(f"\nCould not get back to rest: {error}. Letting go of the arm now.", file=sys.stderr)
        return 1
    except (ConnectionError, OSError):
        print("\nThe servos are not answering, so the arm cannot be driven back to rest.", file=sys.stderr)
        return 1
    finally:
        if driver and driver.lowest_volts is not None:
            print(
                f"Supply voltage: {driver.idle_volts:.1f} V before starting, {driver.lowest_volts:.1f} V at its"
                f" lowest reading (the servos cut out below {LOW_VOLTS:.1f} V)."
            )
        release(bus)
        signal.signal(signal.SIGINT, old_handler)


def main() -> int:
    parser = argparse.ArgumentParser(description="Play a recording back on the real SO-101 leader arm.")
    parser.add_argument("session", nargs="?", help="recording name or file (default: the newest one)")
    parser.add_argument("--speed", type=float, default=1, help="playback speed, at most 1 (default: 1)")
    parser.add_argument("--port", help="serial port of the arm (default: auto-detect)")
    parser.add_argument("--udp-port", type=int, default=PORT, help=f"UDP port on {HOST} the simulator listens on (default: {PORT})")
    args = parser.parse_args()
    if not 0 < args.speed <= 1:
        parser.error("--speed must be above 0 and at most 1")

    if args.session is None:
        recordings = sorted(RECORDINGS.glob("*.txt"), key=lambda path: path.stat().st_mtime)
        if not recordings:
            sys.exit(f"No recordings in {RECORDINGS}. Make one with streamer/record.py first.")
        path = recordings[-1]
    else:
        path = pathlib.Path(args.session)
        if not path.is_file():
            path = RECORDINGS / f"{args.session.removesuffix('.txt')}.txt"
    samples = load_session(path)
    print(f"Recording: {path}")

    try:
        # With the handshake: every servo must answer before any of them is driven.
        bus, calibration = open_bus(args.port or find_port(), handshake=True)
    except (ConnectionError, RuntimeError) as error:
        sys.exit(f"Could not reach all six servos: {error}\nCheck power and cables, and that nothing else is using the arm.")
    return play(bus, calibration, samples, args.speed, args.udp_port)


if __name__ == "__main__":
    sys.exit(main())
