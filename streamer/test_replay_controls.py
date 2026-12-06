#!/usr/bin/env python3
"""Check `stream_angles.py replay --controls`: pause, resume, speed, loop and seek. No arm needed.

    python streamer/test_replay_controls.py

Writes a ten-second recording to a temporary folder, replays it into a socket
of its own, sends the commands the simulator's menu sends, and checks what
comes out: the poses on the socket and the AT lines on standard output.
"""

import pathlib
import socket
import subprocess
import sys
import tempfile
import threading
import time

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from stream_angles import HOST, REST, format_sample, parse_sample  # noqa: E402

HZ, SECONDS = 100, 10


def main() -> int:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((HOST, 0))
    sock.settimeout(0.05)
    port = sock.getsockname()[1]

    with tempfile.TemporaryDirectory() as folder:
        # The gripper goes steadily from 0 to 1, so its value says how far into the recording a pose is.
        path = pathlib.Path(folder) / "ramp.txt"
        count = HZ * SECONDS + 1
        path.write_text(
            "# so101-angles v1\n"
            + "".join(format_sample(i, 1000 + i / HZ, REST[:5] + [i / (count - 1)]) + " 0.000\n" for i in range(count))
        )
        replay = subprocess.Popen(
            [sys.executable, str(HERE / "stream_angles.py"), "--udp-port", str(port), "replay", str(path), "--controls", "--no-return"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
        )
        said = []
        threading.Thread(target=lambda: said.extend(line.split() for line in replay.stdout), daemon=True).start()

        def tell(command: str) -> None:
            replay.stdin.write(command + "\n")
            replay.stdin.flush()

        def listen(seconds: float) -> list[float]:
            """How far into the recording, in seconds, each pose that arrives in this time is."""
            got, until = [], time.perf_counter() + seconds
            while time.perf_counter() < until:
                try:
                    got.append(parse_sample(sock.recv(1024).decode())[2][5] * SECONDS)
                except TimeoutError:
                    pass
            return got

        def last_report() -> tuple[float, float, str]:
            reports = [words for words in said if words[:1] == ["AT"]]
            return float(reports[-1][1]), float(reports[-1][2]), reports[-1][3]

        def check(what: str, ok: bool, detail: str) -> None:
            print(f"{'ok  ' if ok else 'FAIL'}  {what}: {detail}")
            if not ok:
                replay.kill()
                sys.exit(1)

        got = listen(1.0)
        check("plays at the recorded speed", 0.8 < got[-1] < 1.2 and 80 < len(got) < 120, f"{len(got)} poses in 1 s, reaching {got[-1]:.2f} s")
        at, total, state = last_report()
        check("reports where it is", abs(at - got[-1]) < 0.25 and total == SECONDS and state == "playing", f"AT {at} {total} {state}")

        tell("pause")
        listen(0.2)  # let it take effect
        held = listen(0.5)
        check("pause stops the poses", not held and last_report()[2] == "paused", f"{len(held)} poses in 0.5 s, state {last_report()[2]}")

        tell("resume")
        got2 = listen(0.5)
        check("resume carries on from there", got2 and abs(got2[0] - got[-1]) < 0.3, f"paused near {got[-1]:.2f} s, resumed at {got2[0]:.2f} s")

        tell("speed 2")
        listen(0.1)
        fast = listen(1.0)
        check("speed 2 covers two seconds a second", 1.7 < fast[-1] - fast[0] < 2.3, f"{fast[-1] - fast[0]:.2f} s of recording in 1 s")

        tell("speed 1")
        tell("seek 8")
        listen(0.1)
        sought = listen(0.3)
        check("seek jumps", 7.9 < sought[0] < 8.5, f"first pose after seek 8 is at {sought[0]:.2f} s")

        tell("pause")
        listen(0.2)
        tell("seek 3")
        shown = listen(0.3)
        check("seek while paused shows that one pose", len(shown) == 1 and abs(shown[0] - 3) < 0.05, f"{len(shown)} pose(s), at {shown[0]:.2f} s" if shown else "none")

        tell("loop 1")
        tell("seek 9.5")
        tell("resume")
        looped = listen(1.2)
        check("loop starts again after the end", looped[-1] < 1.0 and max(looped) > 9.9, f"went up to {max(looped):.2f} s, then back to {looped[-1]:.2f} s")

        tell("loop 0")
        tell("seek 9.8")
        replay.wait(timeout=3)
        check("without loop it ends by itself", replay.returncode == 0, f"exit {replay.returncode}")

        # Whoever sends the commands going away ends it too, so a looping replay is never left running.
        orphan = subprocess.Popen(
            [sys.executable, str(HERE / "stream_angles.py"), "--udp-port", str(port), "replay", str(path), "--controls", "--loop"],
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
        )
        time.sleep(0.5)
        orphan.stdin.close()
        orphan.wait(timeout=3)
        check("a closed input ends it", orphan.returncode == 0, f"exit {orphan.returncode}")

    print("\nAll replay-control checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
