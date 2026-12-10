#!/usr/bin/env python3
"""Check the demonstration recording, streamer/recordings/demo.txt, and the script that makes it. No arm needed.

    python streamer/test_demo.py

The demonstration is the one recording that comes with the project, so it has
to be safe to play on the real arm as it stands: it must start and end at
rest, stay inside every joint's range and under its speed cap, and keep the
arm out of the table and out of itself. It must also be what make_demo.py makes today.
"""

import contextlib
import io
import math
import pathlib
import subprocess
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import make_demo as M  # noqa: E402
import play_on_arm as P  # noqa: E402
import stream_angles as S  # noqa: E402
import test_play_on_arm as T  # noqa: E402
from record_sliders import limits  # noqa: E402

DEMO = HERE / "recordings" / "demo.txt"
SIMULATOR = HERE.parent / "simulator" / "build" / "simulator"
failures = 0


def check(what: str, ok: bool, seen="") -> None:
    global failures
    failures += not ok
    seen = " | ".join(str(seen).split("\n"))
    print(f"{'ok  ' if ok else 'FAIL'}  {what}" + (f": {seen}" if seen != "" else ""))


def main() -> int:
    if not DEMO.exists():
        sys.exit(f"No demonstration at {DEMO}. Make it with: python streamer/make_demo.py")
    samples = S.load_session(DEMO)
    times, poses = [t for t, _ in samples], [values for _, values in samples]
    seconds = times[-1] - times[0]
    check("the demonstration loads", len(samples) > 1000, f"{len(samples)} samples, {seconds:.1f} s")
    check("it is between half a minute and a minute long", 30 <= seconds <= 60, f"{seconds:.1f} s")
    gaps = [b - a for a, b in zip(times, times[1:])]
    check("its samples are a 120th of a second apart, every one", max(abs(gap - 1 / M.HZ) for gap in gaps) < 2e-6, f"{min(gaps) * 1000:.4f} to {max(gaps) * 1000:.4f} ms")
    rows = [line.split() for line in DEMO.read_text().splitlines() if line and not line.startswith("#")]
    check("numbered from 0, nine fields each", [int(row[0]) for row in rows] == list(range(len(rows))) and all(len(row) == 9 for row in rows))
    check("its header says it is made up, not measured", any("made-up" in line and "not measured" in line for line in DEMO.read_text().splitlines()[:5]))

    rest = P.to_angles(P.rest_pose(T.CAL), T.CAL)
    check("it starts folded at rest", max(abs(a - b) for a, b in zip(poses[0], rest)) < 1e-4, poses[0])
    check("it ends folded at rest", max(abs(a - b) for a, b in zip(poses[-1], rest)) < 1e-4, poses[-1])
    check("play_on_arm.py accepts where it starts", P.at_rest(P.to_ticks(poses[0], T.CAL), T.CAL))
    check("... and where it ends, so the arm is let go at rest", P.at_rest(P.to_ticks(poses[-1], T.CAL), T.CAL))
    lows, highs = limits(T.CAL)
    inside = min(min(v - low, high - v) for pose in poses for v, low, high in zip(pose, lows, highs))
    check("every joint stays inside its calibrated range throughout", inside >= -1e-6, f"nearest to a limit: {inside:.5f}")
    ticks = [P.to_ticks(pose, T.CAL) for pose in poses]
    check("... also as the encoder ticks the servos are sent",
          all(T.CAL[j]["range_min"] <= tick <= T.CAL[j]["range_max"] for pose in ticks for j, tick in zip(S.JOINTS, pose)))

    degree = [math.radians(1)] * 5 + [1 / M.GRIPPER_DEGREES]
    for k, (joint, cap) in enumerate(zip(S.JOINTS, M.FASTEST)):
        fastest = max(abs(b[k] - a[k]) for a, b in zip(poses, poses[1:])) * M.HZ / degree[k]
        check(f"{joint} never goes faster than its cap", fastest <= cap * 1.02, f"{fastest:.1f} of {cap} degrees/s")
    check("no joint outruns what play_on_arm.py will follow", all(cap <= P.PLAY_SPEED for cap in M.FASTEST), f"playback follows up to {P.PLAY_SPEED} degrees/s")
    for k, joint in enumerate(S.JOINTS):
        swing = (max(pose[k] for pose in poses) - min(pose[k] for pose in poses)) / degree[k]
        travel = (highs[k] - lows[k]) / degree[k]
        check(f"it shows off {joint}: at least half of its travel", swing >= 0.5 * travel, f"{swing:.0f} of {travel:.0f} degrees")
    still = sum(1 for a, b in zip(poses, poses[1:]) if a == b) / len(poses)
    check("the arm is moving for most of it", still < 0.35, f"standing still {still * 100:.0f}% of the time")

    if SIMULATOR.exists():
        checked = subprocess.run([str(SIMULATOR), "--check-table", str(DEMO)], capture_output=True, text=True)
        check("the model of the arm stays clear of the table in every sample", checked.returncode == 0 and "stays clear of the table" in checked.stdout,
              checked.stdout.strip().split(": ")[-1])
        checked = subprocess.run([str(SIMULATOR), "--check-self", str(DEMO)], capture_output=True, text=True)
        check("... and clear of itself", checked.returncode == 0 and "stays clear of itself" in checked.stdout, checked.stdout.strip().split(": ")[-1])
    else:
        print("skip  the table check: the simulator has not been built")

    # What make_demo.py makes today is the file that is there: nobody edited one without the other.
    with tempfile.TemporaryDirectory() as folder:
        kept = M.RECORDINGS
        M.RECORDINGS = pathlib.Path(folder)
        try:
            with contextlib.redirect_stdout(io.StringIO()) as said:
                code = M.main()
        finally:
            M.RECORDINGS = kept
        made = (pathlib.Path(folder) / "demo.txt").read_text()
        check("make_demo.py runs and is content with what it makes", code == 0, said.getvalue().strip().split("\n")[-1])
        check("it makes exactly the demonstration that is there", made == DEMO.read_text(), f"{len(made)} characters made, {len(DEMO.read_text())} there")
        check("it does not touch the real one while being tested", DEMO.exists())

    if failures:
        print(f"\n{failures} checks FAILED.")
        return 1
    print("\nAll demonstration checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
