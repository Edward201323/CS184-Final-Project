#!/usr/bin/env python3
"""Make a recording without the arm: the simulator's sliders pose a pretend arm, and its motion is saved.

The simulator starts this from "+ New recording" when "Use the real arm" is
switched off; it is not meant to be run by hand. It reads from standard input,
one line at a time, exactly what drive_arm.py reads:

    six numbers    the pose wanted: five joint angles in radians and the gripper
                   as 0-1, the same units as a streamed sample
    q              finished: save and stop

The pretend arm starts folded at rest and moves towards the pose asked for
with every joint capped at SLIDER_SPEED, so the recording is something the
real arm can follow. Its pose is sent to the streamer's socket and written to
streamer/recordings/NAME.txt in the recorder's own format. When it is told to
finish it adds a move back to rest, so that the recording starts and ends
there, as a recording made by hand should.

Nothing here touches the real arm. It needs the arm's saved calibration only
to know how far each joint can turn.
"""

import argparse
import json
import math
import socket
import sys
import time

import play_on_arm as P
from drive_arm import Goals
from stream_angles import CALIBRATION, HOST, JOINTS, PORT, RECORDINGS, format_sample, pace, way_back

SLIDER_SPEED = 90  # degrees/s cap on every joint of the pretend arm
GRIPPER_DEGREES = 122  # the gripper's 0-1 in degrees, so the speed cap covers it too


def follow(pose: list[float], wanted: list[float], hz: float) -> list[float]:
    """Move every value of `pose` towards `wanted` by at most one step of SLIDER_SPEED."""
    joint_step = math.radians(SLIDER_SPEED) / hz
    steps = [joint_step] * 5 + [SLIDER_SPEED / GRIPPER_DEGREES / hz]
    return [p + min(max(w - p, -step), step) for p, w, step in zip(pose, wanted, steps)]


def limits(calibration: dict) -> tuple[list[float], list[float]]:
    """How far each slider can go: the arm's calibrated range, less the margin play_on_arm.py keeps."""
    lows = P.to_angles([calibration[j]["range_min"] + P.MARGIN_TICKS for j in JOINTS], calibration)
    highs = P.to_angles([calibration[j]["range_max"] - P.MARGIN_TICKS for j in JOINTS], calibration)
    return lows, highs


def record(path, calibration: dict, goals, hz: float, udp_port: int) -> int:
    """Follow `goals` with a pretend arm until they are done, saving and sending every pose. Returns the number saved."""
    lows, highs = limits(calibration)
    pose = P.to_angles(P.rest_pose(calibration), calibration)  # folded at rest, like a recording made by hand
    print("RANGES " + " ".join(f"{low:.5f} {high:.5f}" for low, high in zip(lows, highs)), flush=True)
    print("POSE " + " ".join(f"{value:.5f}" for value in pose), flush=True)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    poses = []
    t = time.time()
    with path.open("x") as file:
        file.write(
            "# so101-angles v1\n"
            f"# columns: seq t_unix_s {' '.join(j + '_rad' for j in JOINTS[:5])} gripper_0to1 read_ms\n"
            f"# recorded {time.strftime('%Y-%m-%dT%H:%M:%S%z')} at {hz:g} Hz\n"
            "# made with the simulator's sliders: a pretend arm, not measured on the real one\n"
            f"# calibration: {json.dumps(calibration)}\n"
        )

        def save(values: list[float], t: float) -> None:
            line = format_sample(len(poses), t, values)
            sock.sendto(line.encode(), (HOST, udp_port))
            file.write(f"{line} 0.000\n")
            poses.append(values)

        try:
            for _ in pace(hz):
                wanted = goals.poll()
                if goals.done:
                    break
                if wanted is not None:
                    # Never past what the real arm can reach.
                    wanted = [min(max(w, low), high) for w, low, high in zip(wanted, lows, highs)]
                    pose = follow(pose, wanted, hz)
                t = time.time()
                save(pose, t)
        except KeyboardInterrupt:
            pass
        # End where it began, at rest, at the pace of a replay's own way back.
        for _, values in zip(pace(hz), way_back(poses, hz) if poses else []):
            t += 1 / hz
            save(values, t)
    return len(poses)


def main() -> int:
    parser = argparse.ArgumentParser(description="Make a recording from the simulator's sliders, without the arm.")
    parser.add_argument("name", help="name for the recording")
    parser.add_argument("--hz", type=float, default=120, help="samples per second (default: 120)")
    parser.add_argument("--udp-port", type=int, default=PORT, help=f"UDP port on {HOST} the simulator listens on (default: {PORT})")
    args = parser.parse_args()
    if sys.stdin.isatty():
        sys.exit("This is started by the simulator's \"+ New recording\" button, which sends it the poses to record.")
    if not CALIBRATION.exists():
        sys.exit(f"No calibration at {CALIBRATION}, so the sliders' limits are unknown. Run servo-check/calibrate_leader.py first.")
    path = RECORDINGS / f"{args.name.removesuffix('.txt')}.txt"
    if path.exists():
        sys.exit(f"{path} already exists; pick another name.")
    path.parent.mkdir(parents=True, exist_ok=True)
    count = record(path, json.loads(CALIBRATION.read_text()), Goals(), args.hz, args.udp_port)
    print(f"Saved {path} ({count} samples)", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
