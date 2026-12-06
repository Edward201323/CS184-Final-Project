"""Take the frame-rate and latency measurements for the report.

    python measurements/measure.py            # three demo playbacks, then 30 s of the live arm
    python measurements/measure.py --no-live  # only the playbacks (no arm needed)

Keep the simulator's window in front and untouched until it says it is done:
behind another window macOS stops pacing it to the screen, and the numbers
then say nothing about the screen. Each session is checked for this and marked
if the window was not in front.

Nothing here moves the arm: the live session only reads the servos' positions.
Everything is written to measurements/data/, and plot.py is run on each session.
"""

import argparse
import pathlib
import signal
import struct
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent
DATA = ROOT / "measurements" / "data"
SIMULATOR = ROOT / "simulator" / "build" / "simulator"
PORT = "18411"  # a spare one, so this never collides with a simulator already open
ARM_USERS = "record.py|play_on_arm|stream_angles|drive_arm|watch_positions"


def frontmost_pid() -> int:
    answer = subprocess.run(
        ["osascript", "-e", 'tell application "System Events" to get unix id of first process whose frontmost is true'],
        capture_output=True, text=True)
    return int(answer.stdout.strip() or 0)


def bring_forward(pid: int) -> None:
    subprocess.run(
        ["osascript", "-e", f'tell application "System Events" to set frontmost of (first process whose unix id is {pid}) to true'],
        capture_output=True)


def picture_size(path: pathlib.Path) -> tuple[int, int]:
    with open(path, "rb") as file:
        return struct.unpack(">II", file.read(24)[16:24])


def session(name: str, seconds: float, extra: list[str], streamer: list[str] | None = None) -> bool:
    """One simulator session, logged. True if its window stayed in front."""
    log, shot = DATA / f"{name}.csv", DATA / f"{name}_window.png"
    for old in (log, shot, DATA / f"{name}.txt"):
        old.unlink(missing_ok=True)
    print(f"\n== {name}: {seconds:g} s. Leave the window in front. ==", flush=True)
    with open(DATA / f"{name}_simulator.log", "w") as out:
        simulator = subprocess.Popen(
            [str(SIMULATOR), "--port", PORT, "--frame-log", str(log), "--screenshots", str(DATA), *extra,
             "--do", f"shot {shot}; wait {seconds:g}; quit"], cwd=ROOT, stdout=out, stderr=subprocess.STDOUT)
    time.sleep(0.6)
    bring_forward(simulator.pid)
    reader = None
    if streamer:
        reader = subprocess.Popen([sys.executable, str(ROOT / "streamer" / "stream_angles.py"), "--udp-port", PORT, *streamer],
                                  cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    in_front = []
    while simulator.poll() is None:
        time.sleep(min(5.0, seconds / 4))
        if simulator.poll() is None:
            in_front.append(frontmost_pid() == simulator.pid)
    if reader:
        reader.send_signal(signal.SIGINT)
        (DATA / f"{name}_streamer.log").write_text(reader.communicate(timeout=15)[0])
    stayed = bool(in_front) and all(in_front)
    width, height = picture_size(shot) if shot.exists() else (0, 0)
    shot.unlink(missing_ok=True)  # only its size was wanted: it says which screen the window was on
    note = f"window {width} x {height} pixels; in front at {sum(in_front)} of {len(in_front)} checks"
    (DATA / f"{name}_conditions.txt").write_text(note + "\n")
    print(note + ("" if stayed else "   <-- NOT IN FRONT: do not use this session"), flush=True)
    return stayed


def plot(name: str, title: str, refresh: float, recording: bool = False) -> None:
    command = [sys.executable, str(ROOT / "measurements" / "plot.py"), str(DATA / f"{name}.csv"),
               "--title", title, "--refresh", f"{refresh:g}"]
    if recording:
        command += ["--recording", str(DATA / f"{name}.txt")]
    result = subprocess.run(command, capture_output=True, text=True)
    summary = "\n".join(line for line in result.stdout.splitlines())
    (DATA / f"{name}_summary.txt").write_text(summary + "\n")
    print(summary + result.stderr[-600:] if result.returncode else summary, flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--runs", type=int, default=3, help="how many times to play the demo (default 3)")
    parser.add_argument("--no-live", action="store_true", help="skip the session that reads the real arm")
    parser.add_argument("--demo-seconds", type=float, default=46, help="length of each playback session")
    parser.add_argument("--live-seconds", type=float, default=30, help="length of the live session")
    parser.add_argument("--refresh", type=float, default=120, help="refresh rate of the screen the window is on")
    parser.add_argument("--tag", default="", help="added to the files' names, for example to keep a second set")
    args = parser.parse_args()
    DATA.mkdir(parents=True, exist_ok=True)
    tag = f"_{args.tag}" if args.tag else ""
    good = True

    for run in range(1, args.runs + 1):
        name = f"demo{tag}_run{run}"
        good &= session(name, args.demo_seconds, ["--play", "demo"])
        plot(name, f"Playing the demo recording, run {run} of {args.runs}", args.refresh)

    if not args.no_live:
        busy = subprocess.run(f"ps -axo pid,command | grep -E '{ARM_USERS}' | grep -v grep", shell=True,
                              capture_output=True, text=True).stdout.strip()
        if busy:
            print(f"\nSkipping the live session: something else is using the arm:\n{busy}")
            good = False
        else:
            name = f"live{tag}"
            good &= session(name, args.live_seconds, [], ["live", "--record", str(DATA / f"{name}.txt")])
            print((DATA / f"{name}_streamer.log").read_text().strip())
            if (DATA / f"{name}.txt").exists():
                plot(name, "Following the real arm (Live arm)", args.refresh, recording=True)
            else:
                print("The arm gave no samples: is it plugged in and powered?")
                good = False

    print("\nDone. " + ("Every session had its window in front." if good else "At least one session cannot be used; see above."))
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
