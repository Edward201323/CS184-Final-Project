# streamer

Sends the SO-101 leader arm's joint angles to the simulator over a local UDP
socket, saves sessions to a file, and replays saved sessions with their
original timing so the simulator can run without the arm.

Reading the arm is read-only: no torque, no writes to the servos. Only one
program can use the arm's serial port, so stop `watch_positions.py` first.

## Run

From the project folder:

```sh
python streamer/stream_angles.py live                    # arm -> socket, Ctrl-C to stop
python streamer/stream_angles.py live --record           # also save to streamer/sessions/<date>-<time>.txt
python streamer/stream_angles.py live --record streamer/sessions/demo.txt   # ... or to a file you name
python streamer/stream_angles.py replay streamer/sessions/FILE.txt          # saved session -> socket
python streamer/stream_angles.py replay streamer/sessions/FILE.txt --loop   # repeat until Ctrl-C
python streamer/stream_angles.py listen                  # print what arrives, once a second
```

`live` samples at 120 Hz by default (`--hz N` to change). `replay --speed 2`
plays twice as fast. `--udp-port N`, placed before the mode, changes the port
for any of them.

`listen` stands in for the simulator: run it in a second terminal to see the
sample rate, lost samples, latency and the current pose. It and the simulator
cannot both listen on the same port.

`replay` and `listen` need only Python; `live` needs LeRobot and the saved
calibration.

## Socket format

One sample is one UDP datagram to `127.0.0.1:18400`, plain ASCII, eight fields
separated by single spaces:

```
seq t shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll gripper
600 1796527214.666448 -0.02302 -1.64023 1.68702 1.28656 -0.05754 0.00504
```

| Field | Meaning |
| --- | --- |
| `seq` | Counts up from 0 by one per datagram; a gap means a datagram was lost |
| `t` | Unix time in seconds when the sample was taken (the same clock as C++ `system_clock`) |
| five joints | Radians, in servo ID order. 0 is the middle of the joint's calibrated travel, as LeRobot defines it |
| `gripper` | 0 to 1 across the trigger's calibrated range, 0 = closed |

In `live`, `t` is taken just before the motor read starts. In `replay`, `seq`
restarts at 0 and `t` is the time of sending, so the receiver measures latency
as `now - t` in both cases.

The angles are the measured ones. The sign and offset that map each joint onto
the URDF are applied in the simulator.

## Recording format

A text file with the same lines as the datagrams, plus a ninth field: how long
that motor read took, in milliseconds. Lines starting with `#` are comments;
the header records the column names, the start time, the sample rate and the
calibration in use.
