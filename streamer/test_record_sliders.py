#!/usr/bin/env python3
"""Check record_sliders.py. Needs no hardware and takes about three seconds.

    python streamer/test_record_sliders.py
"""

import math
import pathlib
import subprocess
import sys
import tempfile
import time

import play_on_arm as P
import record_sliders as R
import stream_angles as A
import test_play_on_arm as T

HERE = pathlib.Path(__file__).resolve().parent


def main():
    # However far the target jumps, no joint goes faster than the cap or changes speed
    # harder than the limit, and each stops exactly on the pose asked for without overshooting.
    hz = 120
    pose, speed, wanted = [0.0] * 6, [0.0] * 6, [1.0, -1.0, 0.5, 0.0, 0.002, 1.0]
    fastest = hardest = 0.0
    for step in range(2000):
        if step == 300:
            wanted = [-1.0, 1.0, 0.5, 0.3, 0.002, 0.0]  # a slider thrown the other way mid-move
        nearer, quicker = R.follow(pose, speed, wanted, hz)
        for k in range(6):
            fastest = max(fastest, abs(quicker[k]) / R.DEGREE[k])
            if nearer[k] != wanted[k]:  # not the last step onto the target, which stops from a crawl
                hardest = max(hardest, abs(quicker[k] - speed[k]) * hz / R.DEGREE[k])
            else:
                assert abs(speed[k]) / R.DEGREE[k] <= 2, "arrived at more than a crawl"
        pose, speed = nearer, quicker
    print(f"fastest {fastest:.1f} degrees/s (cap {R.SLIDER_SPEED}), hardest change of speed {hardest:.1f} degrees/s2"
          f" (limit {R.SLIDER_ACCEL})")
    assert fastest <= R.SLIDER_SPEED + 1e-6
    assert hardest <= R.SLIDER_ACCEL + 1e-6
    assert pose == wanted and speed == [0.0] * 6, (pose, speed)

    # The real thing: run it as the simulator does, on a pipe, into a scratch folder.
    with tempfile.TemporaryDirectory() as folder:
        scratch = pathlib.Path(folder)
        for script in ("record_sliders.py", "drive_arm.py", "play_on_arm.py", "stream_angles.py"):
            (scratch / script).write_text((HERE / script).read_text())
        child = subprocess.Popen(
            [sys.executable, str(scratch / "record_sliders.py"), "made-up", "--udp-port", "18499"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        )
        asked = [0.6, -0.4, 0.3, 0.2, 0.5, 0.9]
        time.sleep(0.5)
        child.stdin.write(" ".join(map(str, asked)) + "\n")
        child.stdin.flush()
        time.sleep(1.2)
        child.stdin.write("9 9 9 9 9 9\n")  # far outside every joint's range
        child.stdin.flush()
        time.sleep(0.8)
        child.stdin.write("q\n")
        child.stdin.flush()
        output, _ = child.communicate(timeout=30)
        assert child.returncode == 0, output
        lines = output.strip().split("\n")
        assert lines[0].startswith("RANGES") and lines[1].startswith("POSE") and lines[-1].startswith("Saved"), output

        samples = A.load_session(scratch / "recordings" / "made-up.txt")
        rest = P.to_angles(P.rest_pose(T.CAL), T.CAL)
        lows, highs = R.limits(T.CAL)
        poses = [values for _, values in samples]
        assert all(abs(a - b) < 1e-4 for a, b in zip(poses[0], rest)), "must start folded at rest"
        assert all(abs(a - b) < 1e-4 for a, b in zip(poses[-1], rest)), "must end back at rest"
        assert all(low - 1e-4 <= v <= high + 1e-4 for pose in poses for v, low, high in zip(pose, lows, highs)), "left the arm's range"
        moved = max(abs(pose[k] - rest[k]) for pose in poses for k in range(5))
        fastest = max(abs(math.degrees(b[k] - a[k])) * 120 for a, b in zip(poses, poses[1:]) for k in range(5))
        print(f"{len(samples)} samples, furthest joint moved {math.degrees(moved):.0f} degrees, fastest joint {fastest:.0f} degrees/s,"
              " starts and ends at rest, stays inside the arm's range.")
        assert moved > math.radians(20) and fastest <= R.SLIDER_SPEED + 1
        assert P.at_rest(P.to_ticks(poses[0], T.CAL), T.CAL), "play_on_arm.py must accept where it starts"

        # With --no-save it moves the pretend arm the same way and writes nothing.
        before = sorted(f.name for f in (scratch / "recordings").iterdir())
        child = subprocess.Popen(
            [sys.executable, str(scratch / "record_sliders.py"), "--no-save", "--udp-port", "18499"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        )
        time.sleep(0.4)
        child.stdin.write(" ".join(map(str, asked)) + "\nq\n")
        child.stdin.flush()
        output, _ = child.communicate(timeout=30)
        assert child.returncode == 0 and output.strip().split("\n")[-1] == "Back at rest.", output
        assert sorted(f.name for f in (scratch / "recordings").iterdir()) == before, "--no-save wrote a file"
        print("--no-save: moved the pretend arm, went back to rest, wrote nothing.")
        # With --exact the pretend arm goes straight to each pose sent, with no easing, as the simulator needs.
        child = subprocess.Popen(
            [sys.executable, str(scratch / "record_sliders.py"), "exactly", "--exact", "--udp-port", "18499"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        )
        time.sleep(0.4)
        # A hundredth of a radian from rest at every joint, towards the middle of its travel so none is cut short.
        near = [value - math.copysign(0.01, value) for value in rest[:5]] + [rest[5]]
        child.stdin.write(" ".join(f"{value:.5f}" for value in near) + "\n")
        child.stdin.flush()
        time.sleep(0.3)
        child.stdin.write("q\n")
        child.stdin.flush()
        output, _ = child.communicate(timeout=30)
        assert child.returncode == 0, output
        poses = [values for _, values in A.load_session(scratch / "recordings" / "exactly.txt")]
        there = [k for k, pose in enumerate(poses) if all(abs(a - b) < 1e-4 for a, b in zip(pose, near))]
        assert there, "never got to the pose that was sent"
        leaving = max(k for k in range(there[0]) if all(abs(a - b) < 1e-4 for a, b in zip(poses[k], rest)))
        cap = math.radians(R.EXACT_SPEED) / 120
        assert there[0] - leaving <= 3, f"took {there[0] - leaving} samples to cover a hundredth of a radian"
        assert all(abs(poses[k][j] - poses[k - 1][j]) <= cap + 1e-5 for k in range(1, there[0] + 1) for j in range(5)), "faster than its cap"
        assert all(abs(a - b) < 1e-4 for a, b in zip(poses[-1], rest)), "must still end back at rest"
        print(f"--exact: reached the pose it was sent in {there[0] - leaving} samples, no faster than its cap, and still ended at rest.")
    print("All record_sliders checks passed.")


if __name__ == "__main__":
    main()
