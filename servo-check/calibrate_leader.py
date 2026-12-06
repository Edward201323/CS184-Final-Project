#!/usr/bin/env python3
"""Calibrate the SO-101 leader arm: capture its middle pose, then each joint's range.

Unlike the other scripts here, this one WRITES to the servos. It stores a
homing offset and position limits in each servo and saves the result to
LeRobot's calibration file, replacing any earlier calibration for that id.

It runs the same routine as `lerobot-calibrate --teleop.type=so101_leader`.
That command cannot start on Python 3.14, where its argument parser
(draccus 0.11.6) crashes, so this calls the routine directly.

Usage:
    python calibrate_leader.py                 # auto-detect the serial port
    python calibrate_leader.py --port /dev/tty.usbmodemXXXX --id my_leader_arm
"""

import argparse

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

from ping_servos import find_port


def main() -> None:
    parser = argparse.ArgumentParser(description="Calibrate the SO-101 leader arm.")
    parser.add_argument("--port", help="serial port of the arm (default: auto-detect)")
    parser.add_argument("--id", default="my_leader_arm", help="name the calibration is saved under")
    args = parser.parse_args()

    leader = SO101Leader(SO101LeaderConfig(port=args.port or find_port(), id=args.id))
    leader.connect(calibrate=False)
    try:
        # Forget the saved calibration so LeRobot records a new one instead of
        # offering to write the saved values back to the servos.
        leader.calibration = {}
        leader.calibrate()
    finally:
        leader.disconnect()


if __name__ == "__main__":
    main()
