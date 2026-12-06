#!/usr/bin/env python3
"""Check that an armed recording saves nothing until it is told to go. No arm needed.

    python streamer/test_record_armed.py

Runs the recorder in `stream_angles.py` against pretend servos, the way the
simulator's menu runs `record.py --armed` for its countdown: the arm is read
and sent to the socket from the start, and the file gets its first sample
only once a line arrives on standard input.
"""

import argparse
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

HZ = 100


class PretendBus:
    """Six servos that answer every read; the elbow swings so the samples are not all alike."""

    def sync_read(self, name, num_retry=0):
        reading = dict.fromkeys(S.JOINTS, 0.0)
        reading["elbow_flex"] = 40 * math.sin(time.time())
        reading["gripper"] = 50.0
        return reading

    def disconnect(self, disable_torque=True):
        pass


def recorder(path: str, udp_port: int, armed: bool) -> int:
    """What this file runs as a separate program: the real recorder, reading the pretend servos."""
    S.open_bus = lambda port, handshake=False: (PretendBus(), {"pretend": True})
    S.find_port = lambda: "pretend arm"
    return S.live(argparse.Namespace(port=None, hz=HZ, record=path, udp_port=udp_port, armed=armed))


def saved(path: pathlib.Path) -> list[tuple[int, float]]:
    """(seq, time) of every sample in the file so far."""
    if not path.exists():
        return []
    lines = [line.split() for line in path.read_text().splitlines() if line and not line.startswith("#")]
    return [(int(fields[0]), float(fields[1])) for fields in lines if len(fields) >= 9]


def check(what: str, ok: bool, detail: str) -> None:
    print(f"{'ok  ' if ok else 'FAIL'}  {what}: {detail}")
    if not ok:
        sys.exit(1)


def main() -> int:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((S.HOST, 0))
    sock.settimeout(0.05)
    port = sock.getsockname()[1]

    def start(path: pathlib.Path, armed: bool = True) -> subprocess.Popen:
        command = [sys.executable, __file__, "--recorder", str(path), str(port)] + (["--armed"] if armed else [])
        return subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL)

    def arriving(seconds: float) -> int:
        count, until = 0, time.perf_counter() + seconds
        while time.perf_counter() < until:
            try:
                sock.recv(1024)
                count += 1
            except TimeoutError:
                pass
        return count

    with tempfile.TemporaryDirectory() as folder:
        path = pathlib.Path(folder) / "take.txt"
        recorder_ = start(path)
        arriving(0.5)  # let it start up
        watched = arriving(0.7)
        check("armed: the arm is sent to the socket before go", watched > 50, f"{watched} samples in 0.7 s")
        check("armed: nothing is saved before go", not saved(path), f"{len(saved(path))} samples in the file")
        went = time.time()
        recorder_.stdin.write(b"go\n")
        recorder_.stdin.flush()
        arriving(1.0)
        recorder_.send_signal(signal.SIGINT)
        recorder_.wait(timeout=3)
        samples = saved(path)
        check("go: saving begins", 70 < len(samples) < 130, f"{len(samples)} samples saved in 1 s at {HZ} Hz")
        check("go: the first sample saved is the first after go", 0 <= samples[0][1] - went < 0.05,
              f"{(samples[0][1] - went) * 1000:.0f} ms after go")
        check("the file numbers its samples from 0", [seq for seq, _ in samples] == list(range(len(samples))),
              f"first {samples[0][0]}, last {samples[-1][0]}")

        path = pathlib.Path(folder) / "called-off.txt"
        recorder_ = start(path)
        arriving(0.8)
        recorder_.send_signal(signal.SIGINT)
        recorder_.wait(timeout=3)
        check("stopped before go: no file is left", recorder_.returncode == 0 and not path.exists(),
              f"exit {recorder_.returncode}, file {'exists' if path.exists() else 'absent'}")

        path = pathlib.Path(folder) / "abandoned.txt"
        recorder_ = start(path)
        arriving(0.8)
        recorder_.stdin.close()
        recorder_.wait(timeout=3)
        check("whoever was to say go has gone: it stops, and no file is left", not path.exists(), f"exit {recorder_.returncode}")

        path = pathlib.Path(folder) / "plain.txt"
        recorder_ = start(path, armed=False)
        arriving(1.0)
        recorder_.send_signal(signal.SIGINT)
        recorder_.wait(timeout=3)
        check("not armed: it saves from the start, as before", len(saved(path)) > 30, f"{len(saved(path))} samples")

    print("\nAll armed-recording checks passed.")
    return 0


if __name__ == "__main__":
    if sys.argv[1:2] == ["--recorder"]:
        sys.exit(recorder(sys.argv[2], int(sys.argv[3]), "--armed" in sys.argv))
    sys.exit(main())
