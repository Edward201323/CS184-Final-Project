#!/usr/bin/env python3
"""Record the SO-101 leader arm as it is moved by hand.

    streamer/record.py            # saves streamer/recordings/<date>-<time>.txt
    streamer/record.py wave       # saves streamer/recordings/wave.txt

Move the arm, then press Ctrl-C to stop and save. Read-only: the arm stays
free to move. The samples are also sent to the socket while recording, so the
simulator or `stream_angles.py listen` can watch, but neither is needed.
"""

import argparse
import sys

from stream_angles import HOST, PORT, RECORDINGS, live


def main() -> int:
    parser = argparse.ArgumentParser(description="Record the SO-101 leader arm as it is moved by hand.")
    parser.add_argument("name", nargs="?", help="name for the recording (default: the date and time)")
    parser.add_argument("--hz", type=float, default=120, help="samples per second (default: 120)")
    parser.add_argument("--udp-port", type=int, default=PORT, help=f"UDP port on {HOST} the simulator listens on (default: {PORT})")
    parser.add_argument(
        "--armed",
        action="store_true",
        help="read and send the arm at once, but save nothing until a line arrives on standard input"
        " (the simulator's menu uses this for its countdown)",
    )
    args = parser.parse_args()
    if args.hz <= 0:
        parser.error("--hz must be positive")
    record = str(RECORDINGS / f"{args.name.removesuffix('.txt')}.txt") if args.name else ""
    return live(argparse.Namespace(port=None, hz=args.hz, record=record, udp_port=args.udp_port, armed=args.armed))


if __name__ == "__main__":
    sys.exit(main())
