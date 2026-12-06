#!/usr/bin/env python3
"""Make the SO-101 leader arm move by itself: each joint swings a little, then returns.

Unlike the read-only scripts here, this one DRIVES the servos. It switches
torque on, moves one joint at a time away from its nearer end stop and back,
then switches torque off so the arm is free to move by hand again.

Start with the arm in its rest position and nothing in its way. When torque
is released at the end, the arm settles wherever gravity takes it.

Usage:
    python move_arm.py                 # 20 degree swings, Ctrl-C to stop
    python move_arm.py --degrees 30 --port /dev/tty.usbmodemXXXX
"""

import argparse
import math
import sys
import time

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

from ping_servos import JOINTS, MODEL, find_port

TICKS_PER_DEGREE = 4096 / 360
STEP_HZ = 50  # goal updates per second while a joint is moving
SWING_SECONDS = 1.5  # time for one swing out, and again for the swing back
MARGIN_TICKS = 60  # keep goals this far inside each joint's calibrated limits
MAX_LAG_TICKS = round(10 * TICKS_PER_DEGREE)  # further behind its goal than this means blocked
MAX_DEGREES = 60
POSITION_MODE = 0
RETRIES = 3


class Blocked(Exception):
    """A joint could not follow its goal."""


def swing_target(position: int, low: int, high: int, swing_ticks: int) -> int:
    """Pick a goal `swing_ticks` away from `position`, on the side with more room."""
    direction = 1 if high - position >= position - low else -1
    return min(max(position + direction * swing_ticks, low + MARGIN_TICKS), high - MARGIN_TICKS)


def glide(bus: FeetechMotorsBus, joint: str, start: int, end: int, seconds: float, check: bool = True) -> None:
    """Move one joint from `start` to `end`, easing in and out so it never jerks."""
    steps = max(1, round(seconds * STEP_HZ))
    for step in range(1, steps + 1):
        step_started = time.perf_counter()
        eased = (1 - math.cos(math.pi * step / steps)) / 2
        goal = round(start + (end - start) * eased)
        bus.write("Goal_Position", joint, goal, normalize=False, num_retry=RETRIES)
        if check:
            actual = bus.read("Present_Position", joint, normalize=False, num_retry=RETRIES)
            if abs(actual - goal) > MAX_LAG_TICKS:
                raise Blocked(f"{joint} is {abs(actual - goal) / TICKS_PER_DEGREE:.0f} degrees behind its goal")
        time.sleep(max(0.0, 1 / STEP_HZ - (time.perf_counter() - step_started)))


def main() -> int:
    parser = argparse.ArgumentParser(description="Swing each joint of the SO-101 leader arm in turn.")
    parser.add_argument("--port", help="serial port of the arm (default: auto-detect)")
    parser.add_argument("--degrees", type=float, default=20, help="how far each joint swings (default: 20)")
    args = parser.parse_args()
    if not 0 < args.degrees <= MAX_DEGREES:
        parser.error(f"--degrees must be between 0 and {MAX_DEGREES}")
    swing_ticks = round(args.degrees * TICKS_PER_DEGREE)

    bus = FeetechMotorsBus(
        port=args.port or find_port(),
        motors={name: Motor(id_, MODEL, MotorNormMode.DEGREES) for name, id_ in JOINTS.items()},
    )
    bus.connect()  # with the handshake: every servo must answer before any of them is driven

    moving = None  # the joint that is away from its start position, if any
    home = {}
    try:
        modes = bus.sync_read("Operating_Mode", normalize=False, num_retry=RETRIES)
        if any(mode != POSITION_MODE for mode in modes.values()):
            print("The servos are not in position mode. Run calibrate_leader.py first.", file=sys.stderr)
            return 1
        lows = bus.sync_read("Min_Position_Limit", normalize=False, num_retry=RETRIES)
        highs = bus.sync_read("Max_Position_Limit", normalize=False, num_retry=RETRIES)

        print(f"Each joint will swing {args.degrees:g} degrees and come back, one at a time.")
        print("Put the arm in its rest position, clear the space around it, and keep your hands off.")
        input("Press Enter to start (Ctrl-C stops and releases the arm)... ")

        home = bus.sync_read("Present_Position", normalize=False, num_retry=RETRIES)
        # A servo jumps to its stored goal the moment torque comes on, so make
        # that goal the position it is already in.
        for joint, position in home.items():
            bus.write("Goal_Position", joint, position, normalize=False, num_retry=RETRIES)
        bus.enable_torque(num_retry=RETRIES)

        for joint in JOINTS:
            target = swing_target(home[joint], lows[joint], highs[joint], swing_ticks)
            print(f"  {joint}: {home[joint]} -> {target} -> {home[joint]}")
            moving = joint
            glide(bus, joint, home[joint], target, SWING_SECONDS)
            glide(bus, joint, target, home[joint], SWING_SECONDS)
            moving = None
        print("Done.")
        return 0
    except Blocked as error:
        print(f"\nStopped: {error}. Something may be in its way.", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\nStopped.")
        return 1
    finally:
        try:
            if moving is not None:
                # Bring the interrupted joint back before letting go, so the arm does not drop.
                here = bus.read("Present_Position", moving, normalize=False, num_retry=RETRIES)
                glide(bus, moving, here, home[moving], 1.0, check=False)
        finally:
            bus.disconnect()  # switches torque off on every servo, then closes the port
            print("Torque is off; the arm is free to move by hand.")


if __name__ == "__main__":
    sys.exit(main())
