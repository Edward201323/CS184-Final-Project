#!/usr/bin/env python3
"""Make a recording without the arm: the simulator's sliders pose a pretend arm, and its motion is saved.

The simulator starts this from "+ New recording" when "Use the real arm" is
switched off; it is not meant to be run by hand. It reads from standard input,
one line at a time, exactly what drive_arm.py reads:

    six numbers    the pose wanted: five joint angles in radians and the gripper
                   as 0-1, the same units as a streamed sample
    q              finished: save and stop

The pretend arm starts folded at rest and moves towards the pose asked for
gently: every joint speeds up and slows down at no more than SLIDER_ACCEL and
never goes faster than SLIDER_SPEED, however far or fast a slider is dragged,
so the recording is something the real arm can follow. Its pose is sent to the
streamer's socket and written to streamer/recordings/NAME.txt in the
recorder's own format. When it is told to finish it goes back to rest in the
same gentle way, so that the recording starts and ends there, as a recording
made by hand should.

With --exact the pretend arm goes straight to each pose it is sent, with no
easing of its own and only a cap a quarter above SLIDER_SPEED, which evens out
poses that arrive in fits and starts. The simulator uses this: it does the
easing itself, with the same limits, because it also has to stop the arm at
the table and at its own parts, and only it knows where those are. The move back to rest at the
end is still made here if the arm is not already there.

With --no-save nothing is written: the sliders just pose the pretend arm,
which is what the simulator's "Edit servos" does when "Move the real arm" is
switched off.

Nothing here touches the real arm. It needs the arm's saved calibration only
to know how far each joint can turn.
"""

import argparse
import contextlib
import json
import math
import socket
import sys
import time

import play_on_arm as P
from drive_arm import Goals
from stream_angles import CALIBRATION, HOST, JOINTS, PORT, RECORDINGS, format_sample, pace

SLIDER_SPEED = 40  # degrees/s: the fastest any joint of the pretend arm goes
SLIDER_ACCEL = 60  # degrees/s per second: how quickly a joint may speed up or slow down
EXACT_SPEED = 1.25 * SLIDER_SPEED  # degrees/s: with --exact, how fast it catches up with the pose it is sent
GRIPPER_DEGREES = 122  # the gripper's 0-1 in degrees, so the same limits cover it
# One degree in a sample's units: radians for the five joints, a fraction of its travel for the gripper.
DEGREE = [math.radians(1)] * 5 + [1 / GRIPPER_DEGREES]


def follow(pose: list[float], speed: list[float], wanted: list[float], hz: float) -> tuple[list[float], list[float]]:
    """One step of the pretend arm towards `wanted`. Returns its new pose and the speed of each joint.

    Each joint heads for its target at up to SLIDER_SPEED, changes speed by at
    most SLIDER_ACCEL, and begins to slow down in time to stop on the target
    rather than at it.
    """
    new_pose, new_speed = [], []
    for p, v, w, degree in zip(pose, speed, wanted, DEGREE):
        fastest, change = SLIDER_SPEED * degree, SLIDER_ACCEL * degree / hz
        left = w - p
        # The speed from which it can still stop exactly on the target, braking at SLIDER_ACCEL.
        stopping = math.sqrt(2 * SLIDER_ACCEL * degree * abs(left))
        aim = math.copysign(min(fastest, stopping), left)
        v += min(max(aim - v, -change), change)
        if abs(left) <= abs(v) / hz and abs(v) <= 2 * change:
            p, v = w, 0.0  # close enough and slow enough: arrive
        else:
            p += v / hz
        new_pose.append(p)
        new_speed.append(v)
    return new_pose, new_speed


def limits(calibration: dict) -> tuple[list[float], list[float]]:
    """How far each slider can go: the arm's calibrated range, less the margin play_on_arm.py keeps."""
    lows = P.to_angles([calibration[j]["range_min"] + P.MARGIN_TICKS for j in JOINTS], calibration)
    highs = P.to_angles([calibration[j]["range_max"] - P.MARGIN_TICKS for j in JOINTS], calibration)
    return lows, highs


def record(path, calibration: dict, goals, hz: float, udp_port: int, exact: bool = False) -> int:
    """Follow `goals` with a pretend arm until they are done, saving and sending every pose. Returns how many.

    With `path` None the poses are sent but not saved. With `exact` the arm
    goes straight to each pose asked for, a little faster than SLIDER_SPEED at
    most: whoever sends them has done the easing.
    """
    lows, highs = limits(calibration)
    rest = P.to_angles(P.rest_pose(calibration), calibration)
    pose, speed = list(rest), [0.0] * len(JOINTS)  # folded at rest and still, like a recording made by hand
    print("RANGES " + " ".join(f"{low:.5f} {high:.5f}" for low, high in zip(lows, highs)), flush=True)
    print("POSE " + " ".join(f"{value:.5f}" for value in pose), flush=True)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    poses = []
    t = time.time()
    with path.open("x") if path else contextlib.nullcontext() as file:
        if file:
            file.write(
                "# so101-angles v1\n"
                f"# columns: seq t_unix_s {' '.join(j + '_rad' for j in JOINTS[:5])} gripper_0to1 read_ms\n"
                f"# recorded {time.strftime('%Y-%m-%dT%H:%M:%S%z')} at {hz:g} Hz\n"
                "# made with the simulator's sliders: a pretend arm, not measured on the real one\n"
                f"# calibration: {json.dumps(calibration)}\n"
            )

        def step(target: list[float]) -> None:
            """Move the pretend arm one step towards `target`, never past what the real arm can reach."""
            nonlocal pose, speed
            pose, speed = follow(pose, speed, target, hz)
            for k, (low, high) in enumerate(zip(lows, highs)):
                if not low <= pose[k] <= high:  # braking a hair late at the very end of a joint's travel
                    pose[k], speed[k] = min(max(pose[k], low), high), 0.0

        def save(values: list[float], t: float) -> None:
            line = format_sample(len(poses), t, values)
            sock.sendto(line.encode(), (HOST, udp_port))
            if file:
                file.write(f"{line} 0.000\n")
            poses.append(values)

        wanted = rest
        try:
            for _ in pace(hz):
                asked = goals.poll()
                if goals.done:
                    break
                if asked is not None:
                    # Never past what the real arm can reach.
                    wanted = [min(max(w, low), high) for w, low, high in zip(asked, lows, highs)]
                if exact:
                    # The poses come once per frame of the simulator, which is not quite once
                    # per sample here, so catch up at a capped speed instead of in jumps.
                    reach = [EXACT_SPEED * degree / hz for degree in DEGREE]
                    pose = [p + min(max(w - p, -r), r) for p, w, r in zip(pose, wanted, reach)]
                    speed = [0.0] * len(JOINTS)
                else:
                    step(wanted)
                t = time.time()
                save(pose, t)
        except KeyboardInterrupt:
            pass
        # End where it began, at rest, moving there just as gently.
        for _ in pace(hz):
            if pose == rest:
                break
            step(rest)
            t += 1 / hz
            save(pose, t)
    return len(poses)


def main() -> int:
    parser = argparse.ArgumentParser(description="Make a recording from the simulator's sliders, without the arm.")
    parser.add_argument("name", nargs="?", help="name for the recording")
    parser.add_argument("--no-save", action="store_true", help="only move the pretend arm; write no recording")
    parser.add_argument("--exact", action="store_true", help="put the arm straight in each pose sent, with no easing of its own")
    parser.add_argument("--hz", type=float, default=120, help="samples per second (default: 120)")
    parser.add_argument("--udp-port", type=int, default=PORT, help=f"UDP port on {HOST} the simulator listens on (default: {PORT})")
    args = parser.parse_args()
    if bool(args.name) == args.no_save:
        parser.error("give a name for the recording, or --no-save, not both")
    if sys.stdin.isatty():
        sys.exit("This is started by the simulator's menu, which sends it the poses to move to.")
    if not CALIBRATION.exists():
        sys.exit(f"No calibration at {CALIBRATION}, so the sliders' limits are unknown. Run tests/servo-check/calibrate_leader.py first.")
    path = None
    if args.name:
        path = RECORDINGS / f"{args.name.removesuffix('.txt')}.txt"
        if path.exists():
            sys.exit(f"{path} already exists; pick another name.")
        path.parent.mkdir(parents=True, exist_ok=True)
    count = record(path, json.loads(CALIBRATION.read_text()), Goals(), args.hz, args.udp_port, args.exact)
    print(f"Saved {path} ({count} samples)" if path else "Back at rest.", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
