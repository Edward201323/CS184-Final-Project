#!/usr/bin/env python3
"""Ping every servo on the SO-101 leader arm and report which ones answer.

This is a read-only health check: it never enables torque or writes to a motor.
Exit code is 0 when all six servos respond with the expected model, 1 otherwise.

Usage:
    python ping_servos.py                 # auto-detect the serial port
    python ping_servos.py --port /dev/tty.usbmodemXXXX
"""

import argparse
import glob
import sys

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

# The SO-101 leader's six joints, in bus-ID order (same layout LeRobot uses).
JOINTS = {
    "shoulder_pan": 1,
    "shoulder_lift": 2,
    "elbow_flex": 3,
    "wrist_flex": 4,
    "wrist_roll": 5,
    "gripper": 6,
}
MODEL = "sts3215"
MODEL_NUMBER = 777  # what an STS3215 reports when pinged
PING_RETRIES = 2


def find_port() -> str:
    """Return the only USB serial port, or exit asking for --port."""
    ports = sorted(glob.glob("/dev/tty.usbmodem*") + glob.glob("/dev/ttyACM*"))
    if len(ports) == 1:
        return ports[0]
    if not ports:
        sys.exit("No USB serial port found. Is the arm's controller board plugged in?")
    sys.exit("Several serial ports found, pick one with --port:\n  " + "\n  ".join(ports))


def read_raw(bus: FeetechMotorsBus, register: str, joint: str) -> int | None:
    try:
        return int(bus.read(register, joint, normalize=False, num_retry=PING_RETRIES))
    except Exception:
        return None


def main() -> int:
    parser = argparse.ArgumentParser(description="Ping all servos on the SO-101 leader arm.")
    parser.add_argument("--port", help="serial port of the arm (default: auto-detect)")
    args = parser.parse_args()
    port = args.port or find_port()

    bus = FeetechMotorsBus(
        port=port,
        motors={name: Motor(id_, MODEL, MotorNormMode.DEGREES) for name, id_ in JOINTS.items()},
    )
    # Skip LeRobot's handshake: it raises on the first missing motor, and we
    # want a full per-motor report instead.
    bus.connect(handshake=False)

    print(f"Port: {port}\n")
    print(f"{'ID':>2}  {'Joint':<14} {'Status':<10} {'Position':>8} {'Volts':>6} {'Temp':>5}")
    failures = 0
    try:
        for name, id_ in JOINTS.items():
            model = bus.ping(name, num_retry=PING_RETRIES)
            if model is None:
                failures += 1
                print(f"{id_:>2}  {name:<14} NO REPLY")
                continue

            if model == MODEL_NUMBER:
                status = "ok"
            else:
                failures += 1
                status = f"model {model}?"

            position = read_raw(bus, "Present_Position", name)  # encoder ticks, 0-4095
            voltage = read_raw(bus, "Present_Voltage", name)  # tenths of a volt
            temperature = read_raw(bus, "Present_Temperature", name)  # deg C
            pos_s = "-" if position is None else str(position)
            volt_s = "-" if voltage is None else f"{voltage / 10:.1f}"
            temp_s = "-" if temperature is None else f"{temperature}C"
            print(f"{id_:>2}  {name:<14} {status:<10} {pos_s:>8} {volt_s:>6} {temp_s:>5}")
    finally:
        # Leave torque alone so the check stays read-only.
        bus.disconnect(disable_torque=False)

    total = len(JOINTS)
    print()
    if failures:
        print(f"FAIL: {failures} of {total} servos did not check out.")
        print("Check the power supply and the daisy-chain cable just before the first missing ID.")
        return 1
    print(f"PASS: all {total} servos responded.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
