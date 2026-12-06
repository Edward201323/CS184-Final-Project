#!/usr/bin/env python3
"""Check stream_angles.py: the sample format, the replay, the listener and the recorder's file. No arm needed.

    python streamer/test_stream_angles.py

The replay and the listener are run as the separate programs they are, into
and out of a socket of this test's own. The recorder is run against pretend
servos (the ones in test_record_armed.py). Takes about fifteen seconds.
"""

import math
import pathlib
import signal
import socket
import subprocess
import sys
import tempfile
import time

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import stream_angles as S  # noqa: E402

SCRIPT = str(HERE / "stream_angles.py")
failures = 0


def check(what: str, ok: bool, seen="") -> None:
    global failures
    failures += not ok
    seen = " | ".join(str(seen).split("\n"))
    print(f"{'ok  ' if ok else 'FAIL'}  {what}" + (f": {seen}" if seen != "" else ""))


def exits(call) -> str | None:
    """What a function says as it gives up with sys.exit, or None if it does not give up."""
    try:
        call()
    except SystemExit as stop:
        return str(stop.code)
    return None


def write_recording(path: pathlib.Path, poses: list[list[float]], hz: float = 100) -> None:
    lines = ["# so101-angles v1", "# a comment", ""]
    lines += [S.format_sample(n, 5000 + n / hz, pose) + " 0.250" for n, pose in enumerate(poses)]
    path.write_text("\n".join(lines) + "\n")


def main() -> int:
    # ---- One sample as text, and back ----
    values = [0.1, -1.5, 1.25, 0.33333, -3.14159, 0.5]
    text = S.format_sample(7, 1234567890.123456, values)
    check("a sample is eight fields of plain text", len(text.split()) == 8, text)
    seq, t, back = S.parse_sample(text)
    check("it reads back the same", (seq, t) == (7, 1234567890.123456) and all(abs(a - b) < 1e-5 for a, b in zip(values, back)), (seq, t, back))
    check("angles are kept to a hundred-thousandth of a radian", S.format_sample(0, 0, [0.123456789] * 6).split()[2] == "0.12346")
    check("a ninth field, as a recording has, is ignored", S.parse_sample(text + " 0.250")[2] == back)
    for bad in ("", "1 2 3", "x 1 0 0 0 0 0 0", "1 1 0 0 0 0 0 zero"):
        try:
            S.parse_sample(bad)
            check(f"a line that is not a sample is refused: {bad!r}", False, "it was read")
        except ValueError:
            check(f"a line that is not a sample is refused: {bad!r}", True)
    said = S.describe([math.radians(10), math.radians(-20.5), 0, 0, 0, 0.5])
    check("the status line shows degrees and the gripper in percent", "pan  +10.0" in said and "lift  -20.5" in said and said.endswith("grip  50%"), said)

    # ---- Keeping time ----
    ticks = S.pace(200)
    started = time.perf_counter()
    for _ in range(51):
        next(ticks)
    took = time.perf_counter() - started
    check("pace(200) gives 200 turns a second", 0.22 < took < 0.32, f"50 turns in {took:.3f} s")
    time.sleep(0.1)  # a stall
    started = time.perf_counter()
    for _ in range(10):
        next(ticks)
    took = time.perf_counter() - started
    check("after a stall it does not rush to catch up", took > 0.035, f"the next 10 turns took {took:.3f} s")

    # ---- The way back to rest that a replay adds ----
    rest = list(S.REST)
    away = [0.5, 0.3, -0.4, 0.2, 0.1, 0.9]
    track = S.way_back([rest, away], 120)
    check("the way back ends exactly at the pose the recording began in", track[-1] == rest, track[-1])
    steps = [max(abs(b[k] - a[k]) * (math.degrees(1) if k < 5 else S.GRIPPER_DEGREES) for k in range(6)) * 120 for a, b in zip([away] + track, track)]
    check("no joint goes faster than RETURN_SPEED on it", max(steps) <= S.RETURN_SPEED * 1.01, f"peak {max(steps):.1f} degrees/s")
    check("it starts and stops gently", steps[0] < 5 and steps[-1] < 5, f"first {steps[0]:.2f}, last {steps[-1]:.2f} degrees/s")
    check("a recording that ends where it began needs no way back", S.way_back([rest, away, rest], 120) == [])
    elsewhere = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    check("one that did not begin at rest goes to rest instead", S.way_back([elsewhere, away], 120)[-1] == rest)

    with tempfile.TemporaryDirectory() as folder:
        folder = pathlib.Path(folder)

        # ---- Reading a recording ----
        poses = [[0.01 * n, -0.01 * n, 0.0, 0.0, 0.0, n / 200] for n in range(201)]  # two seconds, a steady drift
        recording = folder / "drift.txt"
        write_recording(recording, poses)
        loaded = S.load_session(recording)
        check("a recording loads, comments and blank lines skipped", len(loaded) == 201 and loaded[0][0] == 5000 and loaded[-1][1][5] == 1.0, len(loaded))
        check("a recording that is not there is an error", "No session file" in (exits(lambda: S.load_session(folder / "none.txt")) or ""))
        (folder / "empty.txt").write_text("# so101-angles v1\n")
        check("so is one with no samples", "has no samples" in (exits(lambda: S.load_session(folder / "empty.txt")) or ""))
        (folder / "bad.txt").write_text("# so101-angles v1\n0 1.0 0 0 0 0 0 0 0\n1 2.0 0 0\n")
        said = exits(lambda: S.load_session(folder / "bad.txt")) or ""
        check("and one with a bad line, which is named by its number", "bad.txt:3:" in said, said)

        # ---- Replay, as a program, into a socket of our own ----
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((S.HOST, 0))
        sock.settimeout(0.2)
        port = str(sock.getsockname()[1])

        def replay(*options, until=None):
            """Run a replay; returns (samples received, seconds it took, its exit code, what it printed)."""
            child = subprocess.Popen([sys.executable, SCRIPT, "--udp-port", port, "replay", str(recording), *options],
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            got, began = [], time.perf_counter()
            while child.poll() is None:
                try:
                    got.append(S.parse_sample(sock.recv(1024).decode()) + (time.time(),))
                except TimeoutError:
                    pass
                if until and time.perf_counter() - began > until:
                    child.send_signal(signal.SIGINT)
                    until = None
            took = time.perf_counter() - began
            try:
                while True:
                    got.append(S.parse_sample(sock.recv(1024).decode()) + (time.time(),))
            except TimeoutError:
                pass
            return got, took, child.returncode, child.stdout.read()

        got, took, code, said = replay("--no-return")
        check("replay --no-return sends every sample of the recording and no more", len(got) == 201 and code == 0, f"{len(got)} samples, exit {code}")
        check("numbered from 0 with none missing", [g[0] for g in got] == list(range(201)))
        check("with the recording's own values", all(abs(a - b) < 1e-9 for g, pose in zip(got, poses) for a, b in zip(g[2], pose)))
        span = got[-1][3] - got[0][3]
        check("at the recording's own pace", 1.9 < span < 2.15, f"{span:.3f} s for a 2.000 s recording")
        check("each stamped with the moment it was sent, not the moment it was recorded", all(0 <= g[3] - g[1] < 0.05 for g in got),
              f"oldest on arrival {max(g[3] - g[1] for g in got) * 1000:.1f} ms")
        check("it says what it is doing and how much it sent", "Replaying 201 samples (2.0 s)" in said and "Sent 201 samples." in said, said.strip())

        got, took, code, said = replay()
        check("without --no-return it carries on back to rest", len(got) > 201 and all(abs(a - b) < 1e-5 for a, b in zip(got[-1][2], S.REST)),
              f"{len(got)} samples, ending at {got[-1][2]}")
        check("and says so", "back to rest" in said, said.strip())
        got, took, code, said = replay("--no-return", "--speed", "2")
        span = got[-1][3] - got[0][3]
        check("--speed 2 takes half the time", len(got) == 201 and 0.9 < span < 1.15, f"{span:.3f} s")
        got, took, code, said = replay("--no-return", "--loop", until=3.0)
        check("--loop starts again after the last sample, until Ctrl-C", len(got) > 260 and code == 0 and "Sent" in said, f"{len(got)} samples in {took:.1f} s, exit {code}")
        wraps = [n for n in range(1, len(got)) if got[n][2][5] < got[n - 1][2][5]]
        check("... from the recording's first pose, the numbering carrying on", len(wraps) >= 1 and got[wraps[0]][2][5] == 0 and got[wraps[0]][0] == 201,
              f"wrapped at sample {wraps[:1]}")
        sock.close()

        for options, what in ((["replay", str(recording), "--speed", "0"], "a speed of zero"), (["live", "--hz", "0"], "a rate of zero"),
                              (["replay"], "a replay of nothing"), ([], "no mode at all")):
            done = subprocess.run([sys.executable, SCRIPT, *options], capture_output=True, text=True)
            check(f"{what} is refused before anything starts", done.returncode == 2, f"exit {done.returncode}")

        # ---- The listener, as a program, fed from here ----
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.bind((S.HOST, 0))
        listen_port = probe.getsockname()[1]
        probe.close()
        listener = subprocess.Popen([sys.executable, "-u", SCRIPT, "--udp-port", str(listen_port), "listen"], stdout=subprocess.PIPE, text=True)
        first = listener.stdout.readline()
        check("listen says where it is listening", f"Listening on {S.HOST}:{listen_port}" in first, first.strip())
        second = subprocess.run([sys.executable, SCRIPT, "--udp-port", str(listen_port), "listen"], capture_output=True, text=True)
        check("a second listener on the same port says why it cannot", second.returncode != 0 and "Cannot listen" in second.stderr, second.stderr.strip()[:70])
        out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        seq = 0
        began = time.perf_counter()
        while time.perf_counter() - began < 2.3:  # a hundred a second, with samples 50 to 52 never sent, and one that is not a sample
            if seq == 50:
                seq = 53
                out.sendto(b"not a sample", (S.HOST, listen_port))
            out.sendto(S.format_sample(seq, time.time(), [0.5, 0, 0, 0, 0, 0.25]).encode(), (S.HOST, listen_port))
            seq += 1
            time.sleep(0.01)
        listener.send_signal(signal.SIGINT)
        lines = listener.stdout.read().strip().split("\n")
        listener.wait(timeout=5)
        reports = [line for line in lines if " Hz " in line and "lost" in line]
        check("listen reports once a second", len(reports) >= 2, lines)
        rates = [float(line.split("Hz")[0]) for line in reports]
        check("... the rate, near the hundred a second sent", all(70 < r < 110 for r in rates), rates)
        check("... the samples lost, three in all", sum(int(line.split("lost ")[1].split()[0]) for line in reports) == 3, [line.split("latency")[0].strip() for line in reports])
        check("... how old they were on arrival", all(0 <= float(line.split("latency ")[1].split(" ms")[0]) < 20 for line in reports), reports[0])
        check("... and the pose", "pan  +28.6" in reports[0] and "grip  25%" in reports[0], reports[0])
        check("a datagram that is not a sample is named and skipped", any("Bad datagram" in line for line in lines))
        check("Ctrl-C ends it cleanly", listener.returncode == 0, f"exit {listener.returncode}")

        # ---- The recorder's file, from pretend servos ----
        saved = folder / "made.txt"
        recorder = subprocess.Popen([sys.executable, str(HERE / "test_record_armed.py"), "--recorder", str(saved), port], stdout=subprocess.PIPE, text=True)
        time.sleep(1.5)
        recorder.send_signal(signal.SIGINT)
        said = recorder.communicate(timeout=5)[0]
        lines = saved.read_text().splitlines()
        header = [line for line in lines if line.startswith("#")]
        check("a recording begins with four lines of header", len(header) == 4 and lines[:4] == header, header[:2])
        check("... its format", header[0] == "# so101-angles v1", header[0])
        check("... its columns", header[1] == "# columns: seq t_unix_s shoulder_pan_rad shoulder_lift_rad elbow_flex_rad wrist_flex_rad wrist_roll_rad gripper_0to1 read_ms", header[1])
        check("... when it was made and how fast", header[2].startswith("# recorded 20") and header[2].endswith("at 100 Hz"), header[2])
        check("... and the calibration in use", header[3].startswith("# calibration: {"), header[3][:30])
        rows = [line.split() for line in lines[4:]]
        check("every sample has nine fields", rows and all(len(row) == 9 for row in rows), len(rows))
        check("numbered from 0", [int(row[0]) for row in rows] == list(range(len(rows))))
        gaps = [float(b[1]) - float(a[1]) for a, b in zip(rows, rows[1:])]
        check("a hundredth of a second apart", abs(sorted(gaps)[len(gaps) // 2] - 0.01) < 0.002, f"median gap {sorted(gaps)[len(gaps) // 2] * 1000:.2f} ms")
        check("holding what the servos said: the gripper half open", all(float(row[7]) == 0.5 for row in rows))
        check("... in radians, from the servos' degrees", all(abs(float(row[4])) <= math.radians(40) + 1e-5 for row in rows) and any(abs(float(row[4])) > 0.1 for row in rows))
        check("... and how long each read took", all(float(row[8]) >= 0 for row in rows))
        check("it loads as a recording", len(S.load_session(saved)) == len(rows))
        check("it reports what it saved and how the reads went", f"Saved {saved} ({len(rows)} samples)" in said and "Motor read time: median" in said, said.strip().split("\n")[-1])
        again = subprocess.run([sys.executable, str(HERE / "test_record_armed.py"), "--recorder", str(saved), port], capture_output=True, text=True)
        check("a name that is taken is refused, and the recording left alone", again.returncode != 0 and "already exists" in again.stderr and len(saved.read_text().splitlines()) == len(lines),
              again.stderr.strip()[-40:])

    if failures:
        print(f"\n{failures} checks FAILED.")
        return 1
    print("\nAll stream_angles checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
