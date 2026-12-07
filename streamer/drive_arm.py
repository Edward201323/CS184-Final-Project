#!/usr/bin/env python3
"""Move the real SO-101 arm to the poses the simulator's sliders ask for, then fold it back to rest.

The simulator starts this when "Edit servos" is switched on in its menu; it is
not meant to be run by hand. It reads from standard input, one line at a time:

    six numbers    the pose wanted: five joint angles in radians and the gripper
                   as 0-1, the same units as a streamed sample
    q              finished: go back to rest and let go

This DRIVES the servos. Rest is where it lets go of the arm at the end, so if
the arm is not folded at rest when it starts, it first switches the motors on
where the arm lies and folds it to rest, slowly. It then follows the poses it is sent with every joint capped
at EDIT_SPEED, and when it is told to finish, or the simulator goes away, it
goes back to rest the way it came and only then switches the motors off.

The goal it gives the servos waits for the arm: a joint that is slow, because
it is lifting the arm or the supply voltage has sagged, is given time instead
of being called blocked. Only a joint that has stopped moving counts as stuck,
and on the way back to rest that is tried again after a pause before the arm
is let go.

Ctrl-C does the same as "q". A second Ctrl-C lets go of the arm at once,
wherever it is. It also heads back to rest by itself if a joint cannot follow,
which means something is in its way.

Every position it reads from the arm is sent to the streamer's socket, so the
simulator shows where the arm really is, not where it was told to go.
"""

import argparse
import os
import pathlib
import select
import signal
import sys
import time

import play_on_arm as P
from stream_angles import HOST, JOINTS, PORT, find_port, open_bus

EDIT_SPEED = 40  # degrees/s cap on every joint, following the sliders and going back to rest
LOG = pathlib.Path(__file__).resolve().parent / "drive_arm.log"  # what happened in each session, for afterwards
RETURN_TRIES, SETTLE_TICKS = P.RETURN_TRIES, P.SETTLE_TICKS
TRACK_SPACING = round(2 * P.TICKS_PER_DEGREE)  # how far the arm moves before another pose is remembered


Quiet = P.Quiet  # keeps a closed pipe from stopping the arm being put away; see play_on_arm.py


class Logged:
    """Standard output that also keeps a copy of every line, with the time, in the log file."""

    def __init__(self, stream, log) -> None:
        self.stream, self.log = stream, log

    def write(self, text: str) -> int:
        for line in text.splitlines():
            # Not the twice-a-second voltage for the menu: the log has its own line every second.
            if line.strip() and not line.startswith("SUPPLY "):
                note(self.log, line)
        return self.stream.write(text)

    def flush(self) -> None:
        self.stream.flush()


note = P.note
PatientDriver = P.PatientDriver  # the goal waits for the arm; see play_on_arm.py


class Goals:
    """The poses the simulator asks for, read from standard input without ever waiting for one."""

    def __init__(self, stream=None) -> None:
        self.stream = stream or sys.stdin  # kept, so the pipe is not closed behind our back
        self.fd = self.stream.fileno()
        self.unfinished = b""
        self.latest = None  # the newest pose asked for, or None before the first
        self.done = False  # "q" arrived, or the simulator closed its end

    def poll(self) -> list[float] | None:
        """Take everything that has arrived and return the newest pose asked for."""
        while not self.done and select.select([self.fd], [], [], 0)[0]:
            data = os.read(self.fd, 4096)
            if not data:  # the other end is closed: the simulator quit or crashed
                self.done = True
                break
            self.unfinished += data
        *lines, self.unfinished = self.unfinished.split(b"\n")
        for line in lines:
            fields = line.split()
            if fields[:1] == [b"q"]:
                self.done = True
            elif len(fields) == len(JOINTS):
                try:
                    self.latest = [float(field) for field in fields]
                except ValueError:
                    pass  # not numbers: ignore the line
        return self.latest


def remember(track: list[list[int]], pose: list[int]) -> None:
    """Add `pose` to the path the arm has taken, which is what it retraces to get back to rest.

    A pose is kept only once the arm has moved TRACK_SPACING from the last one
    kept. When the arm comes back near a pose it passed earlier, everything
    since then is forgotten: the way home need not repeat a loop.
    """
    if P.farthest(pose, track[-1]) < TRACK_SPACING:
        return
    for index, earlier in enumerate(track[:-1]):
        if P.farthest(pose, earlier) <= P.SHORTCUT_TICKS:
            del track[index + 1 :]
            return
    track.append(pose)


def drive(bus, calibration: dict, goals, udp_port: int = PORT, log=None) -> int:
    """Follow `goals` with the real arm, then take it back to rest. Returns 0 if nothing went wrong.

    With `log`, an open file, the arm's goal, measured position and supply
    voltage are written to it once a second, in encoder ticks.
    """
    stop = P.StopRequests()
    old_handler = signal.getsignal(signal.SIGINT)
    usual_return_speed = P.RETURN_SPEED
    torque_on = False
    driver = None
    try:
        modes = bus.sync_read("Operating_Mode", normalize=False, num_retry=P.RETRIES)
        if any(mode != P.POSITION_MODE for mode in modes.values()):
            print("The servos are not in position mode. Run tests/servo-check/calibrate_leader.py first.", file=sys.stderr)
            return 1

        driver = PatientDriver(bus, calibration, udp_port, log)
        P.RETURN_SPEED = EDIT_SPEED  # the way back is no faster than the way out
        home = driver.read()
        driver.idle_volts = driver.read_volts()
        if not P.at_rest(home, calibration):
            # Rest is where the arm is let go at the end, so take it there first.
            print("The arm is not folded at rest. Folding it there first, slowly...", flush=True)
            for joint, position in zip(JOINTS, home):
                bus.write("Goal_Position", joint, position, normalize=False, num_retry=P.RETRIES)
            signal.signal(signal.SIGINT, stop)
            torque_on = True
            bus.enable_torque(num_retry=P.RETRIES)
            home = P.fold_to_rest(driver, home, calibration, stop)
            if home is None:
                return 1

        # Tell the simulator how far each slider can go and where the arm is now.
        lows = P.to_angles([calibration[j]["range_min"] + P.MARGIN_TICKS for j in JOINTS], calibration)
        highs = P.to_angles([calibration[j]["range_max"] - P.MARGIN_TICKS for j in JOINTS], calibration)
        print("RANGES " + " ".join(f"{low:.5f} {high:.5f}" for low, high in zip(lows, highs)), flush=True)
        print("POSE " + " ".join(f"{value:.5f}" for value in P.to_angles(home, calibration)), flush=True)

        if not torque_on:
            # A servo jumps to its stored goal the moment torque comes on, so
            # make that goal the position it is already in.
            for joint, position in zip(JOINTS, home):
                bus.write("Goal_Position", joint, position, normalize=False, num_retry=P.RETRIES)
            signal.signal(signal.SIGINT, stop)
            torque_on = True
            bus.enable_torque(num_retry=P.RETRIES)
        print("Motors on. The arm follows the sliders.", flush=True)

        track = [home]  # the path taken, thinned out; going back to rest retraces it
        pose = home
        trouble = False
        try:
            while not stop.presses:
                wanted = goals.poll()
                if goals.done:
                    break
                if wanted is not None:
                    pose = P.toward(pose, P.to_ticks(wanted, calibration), P.step_for(EDIT_SPEED))
                remember(track, pose)
                driver.send(pose)
        except P.Blocked as error:
            trouble = True
            print(f"Stopped: {error}. Something may be in its way.", file=sys.stderr, flush=True)
        except ConnectionError:
            trouble = True
            print("Stopped: the servos stopped answering.", file=sys.stderr, flush=True)
            driver.wait_for_contact()
            print("They are answering again and still holding the arm.", flush=True)

        print("Going back to rest...", flush=True)
        if track[-1] != pose:
            track.append(pose)  # where the arm was last sent, so the way back starts from there
        dropouts = stuck = 0
        while True:
            try:
                P.go_home(driver, track, len(track) - 1, stop)
                break
            except ConnectionError:
                dropouts += 1
                if dropouts > 2:
                    raise
                driver.wait_for_contact()  # a dropout on the way back: carry on if they still hold the arm
            except P.Blocked as error:
                # A joint stuck on the way back is more often a tired supply
                # than an obstacle. Hold the arm where it is, which takes
                # little current, let the supply recover, and try again.
                stuck += 1
                if stuck >= RETURN_TRIES:
                    raise
                print(f"Slow getting back: {error}. Resting the motors, then trying again...", flush=True)
                driver.relax()
        driver.settle(home)  # the goal is at rest; give a slow joint time to arrive there too before letting go
        print("Back at rest.", flush=True)
        return 1 if trouble else 0
    except KeyboardInterrupt:
        print("Letting go of the arm now." if torque_on else "Cancelled; the arm was not moved.", flush=True)
        return 1
    except P.Restarted:
        print(
            "The servos restarted in the middle of a move, which makes them let go of the arm."
            " That is what a dip in their supply voltage does.",
            file=sys.stderr,
        )
        return 1
    except P.Blocked as error:
        print(f"Could not get back to rest: {error}. Letting go of the arm now.", file=sys.stderr)
        return 1
    except (ConnectionError, OSError):
        print("The servos are not answering, so the arm cannot be driven back to rest.", file=sys.stderr)
        return 1
    finally:
        if driver and driver.lowest_volts is not None:
            print(
                f"Supply voltage: {driver.idle_volts:.1f} V before starting, {driver.lowest_volts:.1f} V at its"
                f" lowest reading (the servos cut out below {P.LOW_VOLTS:.1f} V).",
                flush=True,
            )
        P.release(bus)
        P.RETURN_SPEED = usual_return_speed
        signal.signal(signal.SIGINT, old_handler)


def main() -> int:
    parser = argparse.ArgumentParser(description="Move the real arm to poses sent by the simulator's sliders.")
    parser.add_argument("--port", help="serial port of the arm (default: auto-detect)")
    parser.add_argument("--udp-port", type=int, default=PORT, help=f"UDP port on {HOST} the simulator listens on (default: {PORT})")
    args = parser.parse_args()
    if sys.stdin.isatty():
        sys.exit("This is started by the simulator's \"Edit servos\" button, which sends it the poses to move to.")
    try:
        log = LOG.open("a")
        note(log, f"---- session started {time.strftime('%Y-%m-%d')} ----")
    except OSError:
        log = None
    sys.stdout, sys.stderr = Quiet(sys.stdout), Quiet(sys.stderr)
    P.LIVE = True  # the menu shows the supply voltage while the motors are on
    if log:
        sys.stdout, sys.stderr = Logged(sys.stdout, log), Logged(sys.stderr, log)
    try:
        # With the handshake: every servo must answer before any of them is driven.
        bus, calibration = open_bus(args.port or find_port(), handshake=True)
    except (ConnectionError, RuntimeError) as error:
        sys.exit(f"Could not reach all six servos: {error}. Check power and cables, and that nothing else is using the arm.")
    return drive(bus, calibration, Goals(), args.udp_port, log)


if __name__ == "__main__":
    sys.exit(main())
