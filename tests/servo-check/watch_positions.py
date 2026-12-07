#!/usr/bin/env python3
"""Show the SO-101 leader arm's joint positions live as it is moved by hand.

Read-only, like ping_servos.py: it never enables torque or writes to a motor,
so the arm stays free to move.

Usage:
    python watch_positions.py                 # live table, Ctrl-C to stop
    python watch_positions.py --port /dev/tty.usbmodemXXXX --hz 60
    python watch_positions.py > session.csv   # piped: one CSV row per sample
"""

import argparse
import sys
import time

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

from ping_servos import JOINTS, MODEL, find_port

TICKS_PER_REV = 4096  # STS3215 encoder resolution
CENTER_TICKS = TICKS_PER_REV // 2  # shown as 0 degrees
READ_RETRIES = 1
GAUGE_WIDTH = 33  # odd, so the centre mark sits on a cell

HIDE_CURSOR, SHOW_CURSOR, CLEAR_TO_EOL = "\033[?25l", "\033[?25h", "\033[K"


def to_degrees(ticks: int) -> float:
    """Convert encoder ticks to degrees away from the encoder's centre."""
    return (ticks - CENTER_TICKS) * 360 / TICKS_PER_REV


def gauge(ticks: int) -> str:
    """Draw where `ticks` sits in the encoder's 0-4095 range."""
    cells = ["─"] * GAUGE_WIDTH
    cells[GAUGE_WIDTH // 2] = "┼"
    fraction = min(max(ticks, 0), TICKS_PER_REV - 1) / (TICKS_PER_REV - 1)
    cells[round(fraction * (GAUGE_WIDTH - 1))] = "●"
    return "".join(cells)


def render_table(port: str, ticks: dict[str, int] | None, status: str) -> list[str]:
    scale = "0" + " " * (GAUGE_WIDTH - 5) + "4095"
    lines = [
        f"Port: {port}   (Ctrl-C to stop)",
        "",
        f"{'ID':>2}  {'Joint':<14} {'Ticks':>5} {'Degrees':>8}  {scale}",
    ]
    for name, id_ in JOINTS.items():
        if ticks is None:
            lines.append(f"{id_:>2}  {name:<14} {'-':>5} {'-':>8}")
        else:
            lines.append(
                f"{id_:>2}  {name:<14} {ticks[name]:>5} {to_degrees(ticks[name]):>+8.1f}  {gauge(ticks[name])}"
            )
    lines += ["", status]
    return lines


def main() -> int:
    parser = argparse.ArgumentParser(description="Show the SO-101 leader arm's joint positions live.")
    parser.add_argument("--port", help="serial port of the arm (default: auto-detect)")
    parser.add_argument("--hz", type=float, default=30, help="samples per second (default: 30)")
    args = parser.parse_args()
    if args.hz <= 0:
        parser.error("--hz must be positive")
    port = args.port or find_port()

    bus = FeetechMotorsBus(
        port=port,
        motors={name: Motor(id_, MODEL, MotorNormMode.DEGREES) for name, id_ in JOINTS.items()},
    )
    # No handshake, as in ping_servos.py: a missing servo is reported in the
    # status line instead of aborting the connection.
    bus.connect(handshake=False)

    live = sys.stdout.isatty()  # a terminal gets the redrawn table, a pipe gets CSV
    out = sys.stdout
    if live:
        out.write(HIDE_CURSOR)
    else:
        out.write("t_s," + ",".join(f"{name}_deg" for name in JOINTS) + "\n")

    period = 1 / args.hz
    start = next_sample = time.perf_counter()
    window_start, window_samples, rate = start, 0, None
    last_ticks = None
    failing = False
    lines_drawn = 0
    try:
        while True:
            now = time.perf_counter()
            try:
                # One sync-read packet returns all six positions from the same instant.
                last_ticks = bus.sync_read("Present_Position", normalize=False, num_retry=READ_RETRIES)
                ok = True
            except ConnectionError:
                ok = False

            # Close the one-second window before counting this sample, so each
            # sample lands in exactly one window.
            if now - window_start >= 1:
                rate = window_samples / (now - window_start)
                window_start, window_samples = now, 0
            if ok:
                window_samples += 1

            if live:
                if not ok:
                    status = "NO REPLY: check power and cables, then run ping_servos.py to find the missing servo."
                elif rate is None:
                    status = "Reading..."
                else:
                    status = f"Reading at {rate:.0f} Hz. Degrees are measured from the encoder centre (tick {CENTER_TICKS})."
                lines = render_table(port, last_ticks, status)
                frame = f"\033[{lines_drawn}A" if lines_drawn else ""
                frame += "".join(line + CLEAR_TO_EOL + "\n" for line in lines)
                out.write(frame)
                lines_drawn = len(lines)
            elif ok:
                degrees = ",".join(f"{to_degrees(last_ticks[name]):.2f}" for name in JOINTS)
                out.write(f"{now - start:.4f},{degrees}\n")
            if not live and ok != (not failing):
                print("Arm stopped replying." if not ok else "Arm is replying again.", file=sys.stderr)
            failing = not ok
            out.flush()

            next_sample += period
            delay = next_sample - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_sample = time.perf_counter()  # fell behind; don't burst to catch up
    except KeyboardInterrupt:
        return 0
    except OSError as error:
        print(f"\nLost the serial port ({error}). Was the arm unplugged?", file=sys.stderr)
        return 1
    finally:
        if live:
            out.write(SHOW_CURSOR)
            out.flush()
        # Leave torque alone so this stays read-only.
        try:
            bus.disconnect(disable_torque=False)
        except Exception:
            pass  # the port is already gone


if __name__ == "__main__":
    sys.exit(main())
