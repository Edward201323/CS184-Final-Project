#!/usr/bin/env python3
"""Write streamer/recordings/demo.txt: a made-up recording that shows what the arm can do.

    python streamer/make_demo.py

No arm is involved. The motion is a list of poses, joined by smooth curves and
timed so that no joint goes faster than its cap. The arm unfolds from rest,
stands up and waves, sweeps from far left to far right at arm's length, picks
something up from one side of the platform and puts it down on the other,
draws a loop in the air, and folds itself away again.

It starts and ends folded at rest and stays inside the arm's calibrated
range, so it plays on the real arm like any other recording. It needs the
arm's saved calibration for that range and for where rest is. If the
simulator has been built, it is also asked whether the motion ever puts the
model of the arm into the table.
"""

import json
import math
import pathlib
import subprocess
import sys

import play_on_arm as P
from record_sliders import GRIPPER_DEGREES, limits
from stream_angles import CALIBRATION, JOINTS, RECORDINGS, format_sample

NAME = "demo"
HZ = 120
STARTED = 1_796_500_000.0  # the time written on the first sample: fixed, so the file is the same every time it is made
# The fastest each joint goes, in degrees a second (the gripper's 0-1 counted as its 122 degrees).
# The shoulder and elbow carry the arm's weight, so they are the gentlest.
FASTEST = [55, 42, 52, 80, 110, 110]
SMOOTHING = 0.2  # seconds: corners in the speed are rounded off over this long

# Poses, in the units of the menu's sliders: degrees for shoulder pan,
# shoulder lift, elbow, wrist flex and wrist roll (0 is the middle of the
# joint's travel), then the gripper from 0 (closed) to 1 (open). After each,
# how long to stay there in seconds; None means sweep straight through it.
PICK, PLACE = 32, -32  # shoulder pan, in degrees, of the two spots on the platform
OPEN, SHUT = 0.97, 0.12  # the gripper wide open, and closed on something
LOOP = [  # one turn of a loop drawn in the air in front of the arm
    (
        50 * math.sin(a),
        20 + 22 * math.cos(a),
        -35 - 28 * math.cos(a),
        15 + 15 * math.sin(2 * a),
        120 * math.sin(a),
        0.55 + 0.4 * math.cos(2 * a),
        None,
    )
    for a in (math.radians(step * 30) for step in range(13))
]
POSES = [
    ("rest", 0.6),
    # Unfold: the gripper tips up off the table first, then the arm rises.
    (1.6, -88, 92, 40, 70, 0.13, None),
    (0, -45, 45, 45, 0, 0.4, None),
    # Stand up and wave.
    (0, 10, 5, 0, 0, 0.5, 0.15),
    (0, 10, 5, -28, 80, OPEN, None),
    (0, 10, 5, 28, -80, 0.1, None),
    (0, 10, 5, -28, 80, OPEN, None),
    (0, 10, 5, 0, 0, 0.6, 0.1),
    # Reach out to the left, and sweep all the way round to the right at arm's length.
    (-95, 35, -45, 30, -45, 0.9, 0.15),
    (0, 50, -70, 15, 0, 0.5, None),
    (95, 35, -45, 30, 45, 0.9, 0.15),
    # Pick something up on one side of the platform. The gripper is turned a
    # quarter of a turn, so that its jaw closes sideways and not down into the table ...
    (PICK, 0, 35, 80, 90, OPEN, None),
    (PICK, 20, 35, 85, 90, OPEN, 0.2),
    (PICK, 20, 35, 85, 90, SHUT, 0.2),
    (PICK, -5, 30, 75, 90, SHUT, None),
    # ... carry it over the top ...
    (0, -18, 18, 68, 90, SHUT, None),
    (PLACE, -5, 30, 75, 90, SHUT, None),
    # ... and put it down on the other.
    (PLACE, 20, 35, 85, 90, SHUT, 0.2),
    (PLACE, 20, 35, 85, 90, OPEN, 0.2),
    (PLACE, -5, 30, 75, 90, 0.6, None),
    # Draw a loop in the air.
    *LOOP,
    # Fold away.
    (0, -45, 45, 45, 40, 0.3, None),
    (1.6, -88, 92, 40, 70, 0.13, None),
    ("rest", 0.6),
]


def as_sample(pose) -> list[float]:
    """A pose from the list above in a sample's units: radians, and the gripper as 0-1."""
    return [math.radians(angle) for angle in pose[:5]] + [pose[5]]


def curve(knots: list[list[float]], times: list[float], stops: list[bool], t: float) -> list[float]:
    """Where the arm is at time `t` on the smooth curve through `knots`, which it reaches at `times`.

    Between two knots each joint follows a cubic that leaves the first and
    arrives at the second with a set speed (a cubic Hermite spline). The speed
    at a knot is the average slope either side of it, as in a Catmull-Rom
    spline, except that it is zero where the arm stops, and zero or cut back
    where the average would carry a joint past the knot and back again. So no
    joint ever goes beyond the poses it was given.
    """
    k = max(1, min(len(times) - 1, next((i for i, at in enumerate(times) if at >= t), len(times) - 1)))
    h = times[k] - times[k - 1]
    u = min(max((t - times[k - 1]) / h, 0), 1)
    out = []
    for j in range(len(knots[0])):

        def slope(i: int) -> float:
            if stops[i] or i == 0 or i == len(knots) - 1:
                return 0.0
            before = (knots[i][j] - knots[i - 1][j]) / (times[i] - times[i - 1])
            after = (knots[i + 1][j] - knots[i][j]) / (times[i + 1] - times[i])
            if before * after <= 0:
                return 0.0  # the joint turns round here: come to rest
            mean = (knots[i + 1][j] - knots[i - 1][j]) / (times[i + 1] - times[i - 1])
            return math.copysign(min(abs(mean), 3 * abs(before), 3 * abs(after)), mean)

        a, b = knots[k - 1][j], knots[k][j]
        out.append(
            (2 * u**3 - 3 * u**2 + 1) * a
            + (u**3 - 2 * u**2 + u) * h * slope(k - 1)
            + (-2 * u**3 + 3 * u**2) * b
            + (u**3 - u**2) * h * slope(k)
        )
    return out


def main() -> int:
    if not CALIBRATION.exists():
        sys.exit(f"No calibration at {CALIBRATION}, so where rest is and how far the joints turn are unknown.")
    calibration = json.loads(CALIBRATION.read_text())
    rest = P.to_angles(P.rest_pose(calibration), calibration)
    lows, highs = limits(calibration)
    degree = [math.radians(1)] * 5 + [1 / GRIPPER_DEGREES]  # one degree in each joint's units

    # The list above as knots: a pose that is stayed at is two knots, one to arrive at and one to leave from.
    knots, stops, stays = [], [], []
    for pose in POSES:
        values = list(rest) if pose[0] == "rest" else as_sample(pose)
        for joint, value, low, high in zip(JOINTS, values, lows, highs):
            if not low - 1e-9 <= value <= high + 1e-9:
                sys.exit(f"{pose}: {joint} is outside the arm's calibrated range.")
        stay = pose[-1]
        knots.append(values)
        stops.append(stay is not None)
        stays.append(stay or 0)

    # How long each move takes: long enough for the joint with furthest to go, then
    # longer wherever the curve still makes a joint faster than its cap.
    def lay_out(spans: list[float]):
        times, points, halts = [0.0], [knots[0]], [stops[0]]
        for i in range(len(knots)):
            if i:
                times.append(times[-1] + spans[i - 1])
                points.append(knots[i])
                halts.append(stops[i])
            if stays[i]:
                times.append(times[-1] + stays[i])
                points.append(knots[i])
                halts.append(True)
        return times, points, halts

    def how_far(a, b) -> float:
        return max(abs(q - p) / (unit * cap) for p, q, unit, cap in zip(a, b, degree, FASTEST))

    spans = [max(0.3, 1.25 * how_far(a, b)) for a, b in zip(knots, knots[1:])]
    for _ in range(6):
        times, points, halts = lay_out(spans)
        samples = [curve(points, times, halts, n / HZ) for n in range(round(times[-1] * HZ) + 1)]
        # Which move each moment belongs to, and how fast the fastest joint is going then, as a fraction of its cap.
        starts = [0.0]
        for i, span in enumerate(spans):
            starts.append(starts[-1] + stays[i] + span)
        worst = [0.0] * len(spans)
        for n in range(1, len(samples)):
            move = max(0, min(len(spans) - 1, next((i for i, at in enumerate(starts) if at > n / HZ), len(starts)) - 1))
            worst[move] = max(worst[move], how_far(samples[n - 1], samples[n]) * HZ)
        if max(worst) <= 1.0:
            break
        spans = [span * max(1.0, 1.03 * over) for span, over in zip(spans, worst)]

    # Round off the corners in the speed: each sample becomes the average of those around it.
    width = round(SMOOTHING * HZ / 2)
    padded = [samples[0]] * width + samples + [samples[-1]] * width
    samples = [
        [sum(padded[n + offset][j] for offset in range(2 * width + 1)) / (2 * width + 1) for j in range(6)]
        for n in range(len(samples))
    ]
    samples[0], samples[-1] = list(rest), list(rest)

    # Check it before writing anything.
    for values in samples:
        for joint, value, low, high in zip(JOINTS, values, lows, highs):
            assert low - 1e-6 <= value <= high + 1e-6, f"{joint} leaves the arm's range"
    assert P.at_rest(P.to_ticks(samples[0], calibration), calibration), "must start at rest"
    assert P.at_rest(P.to_ticks(samples[-1], calibration), calibration), "must end at rest"
    speeds = [max(abs(b[j] - a[j]) * HZ / degree[j] for a, b in zip(samples, samples[1:])) for j in range(6)]
    turns = [max(abs(c[j] - 2 * b[j] + a[j]) * HZ * HZ / degree[j] for a, b, c in zip(samples, samples[1:], samples[2:])) for j in range(6)]
    for joint, speed, cap, turn in zip(JOINTS, speeds, FASTEST, turns):
        assert speed <= cap * 1.02, f"{joint} reaches {speed:.0f} degrees/s, over its cap of {cap}"
        print(f"  {joint:14s} fastest {speed:5.1f} degrees/s (cap {cap}), hardest change of speed {turn:5.0f} degrees/s2")

    path = RECORDINGS / f"{NAME}.txt"
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w") as file:
        file.write(
            "# so101-angles v1\n"
            f"# columns: seq t_unix_s {' '.join(j + '_rad' for j in JOINTS[:5])} gripper_0to1 read_ms\n"
            f"# made by streamer/make_demo.py at {HZ} Hz: a made-up demonstration, not measured on the real arm\n"
            f"# calibration: {json.dumps(calibration)}\n"
        )
        for n, values in enumerate(samples):
            file.write(f"{format_sample(n, STARTED + n / HZ, values)} 0.000\n")
    print(f"Saved {path}: {len(samples)} samples, {(len(samples) - 1) / HZ:.1f} s.")

    simulator = pathlib.Path(__file__).resolve().parent.parent / "simulator" / "build" / "simulator"
    if simulator.exists():
        checked = subprocess.run([str(simulator), "--check-table", str(path)], capture_output=True, text=True)
        said = checked.stdout.strip().split("\n")[-1] if checked.stdout.strip() else ""
        if ": " in said and "table" in said:
            print("Table: " + said.split(": ", 1)[1])
            return checked.returncode
    return 0


if __name__ == "__main__":
    sys.exit(main())
