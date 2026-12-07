# servo-check

Hardware sanity check for the CS 184 Robotic Arm Simulator: confirms that all
six servos on the SO-101 **leader** arm answer on the bus before we try to read
joint angles from them.

The check is read-only. It pings each servo and reads position, voltage, and
temperature. It never enables torque or writes to a motor, so the arm stays
free to move by hand.

## Run

Plug in the arm's USB cable and its power supply, then:

```sh
python ping_servos.py
```

The serial port is auto-detected when exactly one is connected. Otherwise pass
it explicitly (find it with `lerobot-find-port`):

```sh
python ping_servos.py --port /dev/tty.usbmodem5B421340911
```

Expected output:

```
ID  Joint          Status     Position  Volts  Temp
 1  shoulder_pan   ok             2242    4.9   22C
 ...
 6  gripper        ok             2038    4.9   23C

PASS: all 6 servos responded.
```

The exit code is 0 on PASS and 1 if any servo is missing or reports an
unexpected model, so the script can gate other tooling.

## Watch positions live

Once the check passes, `watch_positions.py` shows every joint's position as the
arm is moved by hand. It is read-only too.

```sh
python watch_positions.py            # Ctrl-C to stop
python watch_positions.py --hz 60    # sample rate, default 30
```

```
ID  Joint          Ticks  Degrees  0                            4095
 1  shoulder_pan    2393    +30.3  ────────────────┼──●─────────────
 ...
 6  gripper         2038     -0.9  ────────────────●────────────────

Reading at 30 Hz. Degrees are measured from the encoder centre (tick 2048).
```

Degrees are the raw encoder angle away from tick 2048, not LeRobot's calibrated
joint angle, and they jump between +180 and -180 if a joint crosses the
encoder's 4095/0 wrap point. The gauge shows where each joint sits in the
encoder's range, so a dot near either end means that joint is close to wrapping.

Redirect the output to log a session instead: it then writes one CSV row per
sample (seconds since start, then the six angles in degrees).

```sh
python watch_positions.py > session.csv
```

## Calibrate

`calibrate_leader.py` is the one script here that writes to the servos: it
stores a homing offset and position limits in each one and replaces the saved
LeRobot calibration. Stop `watch_positions.py` first, since only one program
can use the serial port.

```sh
python calibrate_leader.py
```

1. Hold every joint about halfway through its travel, then press Enter.
2. Move each joint except wrist roll slowly from one end stop to the other,
   then press Enter.

It runs the same routine as `lerobot-calibrate --teleop.type=so101_leader`,
which cannot start on Python 3.14 (its argument parser crashes with
`TypeError: str | None is not callable`).

## Move the arm

`move_arm.py` drives the servos: it switches torque on, swings each joint in
turn away from its nearer end stop and back, then switches torque off. Start
with the arm in its rest position, nothing in its way, and `watch_positions.py`
stopped.

```sh
python move_arm.py                # 20 degree swings
python move_arm.py --degrees 30   # up to 60
```

It waits for Enter before moving. Ctrl-C returns the moving joint to where it
started and releases the arm. It also stops by itself if a joint falls more
than 10 degrees behind its goal, which means something is blocking it.

## Requirements

Python with [LeRobot](https://huggingface.co/docs/lerobot/en/so101) and its
Feetech support installed (`pip install 'lerobot[feetech]'`).

## Reading the table

| Column   | Meaning                                                        |
| -------- | -------------------------------------------------------------- |
| Status   | `ok` = replied as an STS3215; `NO REPLY` = nothing on that ID   |
| Position | Raw encoder ticks, 0-4095 per revolution (uncalibrated)         |
| Volts    | Supply voltage seen by the servo                                |
| Temp     | Servo temperature                                               |

## If a servo is missing

The servos are daisy-chained from ID 1 (shoulder pan) out to ID 6 (gripper), so
a break usually drops every ID after it.

- All six missing: check the power supply and that the right port is selected.
- IDs from N onward missing: reseat the cable between servo N-1 and servo N.
- One ID missing in the middle: that servo's ID may have been reset; redo
  `lerobot-setup-motors`.
