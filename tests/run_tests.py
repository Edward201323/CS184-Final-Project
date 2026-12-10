#!/usr/bin/env python3
"""Build the simulator and run every test in the project. No arm needed; takes about three minutes.

    python tests/run_tests.py              # everything
    python tests/run_tests.py --no-menu    # skip the part that opens simulator windows (about a minute and a half)

Nothing here touches the real arm, the serial port or the project's own
recordings. The motors' scripts are run against simulated servos.

What runs, in order:

    build                 cmake, for the simulator and its unit tests
    unit tests            simulator/build/simulator_tests: the loaders, the mathematics, forward and inverse
                          kinematics, the arm against itself, the socket, the PNG writer, the shapes and the
                          child process
    forward kinematics    simulator/check_fk.py: against the same chain worked out in NumPy and SciPy
    inverse kinematics    simulator --check-ik: random targets, followed and jumped to
    stream_angles         streamer/test_stream_angles.py: the sample format, replay, listen, the recorder's file
    replay controls       streamer/test_replay_controls.py: pause, resume, speed, loop, seek
    armed recording       streamer/test_record_armed.py: nothing is saved before "go"
    slider recording      streamer/test_record_sliders.py: the pretend arm's speed limits, range and return to rest
    play on the arm       streamer/test_play_on_arm.py: sixteen cases on simulated servos
    drive the arm         streamer/test_drive_arm.py: seventeen cases on simulated servos
    demonstration         streamer/test_demo.py: the recording that comes with the project
    menu                  simulator/test_menu.py: every feature of the menu, in the real simulator
"""

import pathlib
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent
SIM = ROOT / "simulator"
BUILD = SIM / "build"
PYTHON = sys.executable


def main() -> int:
    suites = [
        ("build", [["cmake", "-S", str(SIM), "-B", str(BUILD)], ["cmake", "--build", str(BUILD)]]),
        ("unit tests", [[str(BUILD / "simulator_tests")]]),
        ("forward kinematics", [[PYTHON, str(SIM / "check_fk.py")]]),
        ("inverse kinematics", [[str(BUILD / "simulator"), "--check-ik", "1000"]]),
        ("stream_angles", [[PYTHON, str(ROOT / "streamer" / "test_stream_angles.py")]]),
        ("replay controls", [[PYTHON, str(ROOT / "streamer" / "test_replay_controls.py")]]),
        ("armed recording", [[PYTHON, str(ROOT / "streamer" / "test_record_armed.py")]]),
        ("slider recording", [[PYTHON, str(ROOT / "streamer" / "test_record_sliders.py")]]),
        ("play on the arm", [[PYTHON, str(ROOT / "streamer" / "test_play_on_arm.py")]]),
        ("drive the arm", [[PYTHON, str(ROOT / "streamer" / "test_drive_arm.py")]]),
        ("demonstration", [[PYTHON, str(ROOT / "streamer" / "test_demo.py")]]),
        ("menu", [[PYTHON, str(SIM / "test_menu.py")]]),
    ]
    if "--no-menu" in sys.argv:
        suites = [suite for suite in suites if suite[0] != "menu"]

    failed = []
    began = time.perf_counter()
    for name, commands in suites:
        started = time.perf_counter()
        print(f"{name:20s} ", end="", flush=True)
        said, code, printed = "", 0, ""
        for command in commands:
            done = subprocess.run(command, capture_output=True, text=True, cwd=ROOT)
            said, code, printed = done.stdout + done.stderr, done.returncode, done.stdout
            if code:
                break
        lines = [line for line in said.strip().split("\n") if line.strip()]
        summary = [line for line in printed.strip().split("\n") if line.strip()]  # what it printed, not what a test case said on the way
        last = summary[-1].strip() if summary else ""
        print(f"{'ok  ' if code == 0 else 'FAIL'} {time.perf_counter() - started:5.1f} s  {last[:110]}")
        if code:
            failed.append(name)
            print("    " + "\n    ".join(lines[-25:]))
            if name == "build":
                break  # nothing else can run without it

    took = time.perf_counter() - began
    if failed:
        print(f"\nFAILED: {', '.join(failed)}. {took:.0f} s.")
        return 1
    print(f"\nEverything passed: {len(suites)} suites in {took:.0f} s.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
