# streamer

Records the SO-101 leader arm as it is moved by hand, sends its joint angles to
the simulator over a local UDP socket, and plays recordings back: into the
socket, so the simulator can run without the arm, or on the real arm.

The scripts are in this folder and every recording is saved in its
`recordings/` subfolder. Run the commands below from the project folder.

Only one program can use the arm's serial port at a time, so stop
`watch_positions.py` and any other script here before starting another.

## Record

```sh
streamer/record.py          # saves streamer/recordings/<date>-<time>.txt
streamer/record.py wave     # saves streamer/recordings/wave.txt
```

The simulator's **+ New recording** button does the same and names the files
`take-01`, `take-02` and so on. It runs `record.py NAME --armed`: the arm is
read and sent to the socket at once, so the screen follows it, but nothing is
saved until a line arrives on standard input, which the menu sends when its
3, 2, 1 countdown ends. The file's first sample is the first one read after
that. Stopped before then, it leaves no file.
`python streamer/test_record_armed.py` checks this on pretend servos.

Recordings stay on this computer: git ignores everything in `recordings/`
except `demo.txt`, a made-up demonstration that comes with the project. In
about 45 seconds the arm unfolds, waves, sweeps from far left to far right at
arm's length, picks something up on one side of the platform and puts it down
on the other, draws a loop in the air and folds away. It starts and ends at
rest, stays inside the calibrated range and clear of the table and of itself, and no joint
goes faster than 110 degrees a second (the shoulder and elbow no faster than
55). `python streamer/make_demo.py` writes it again from the list of poses at
the top of that script.

It can also make a recording with no arm at all. With **Use the real arm**
switched off, the simulator starts `record_sliders.py`, which is not run by
hand: the menu's six sliders move a pretend arm, and its motion is saved in
the same format. However fast or far a slider is dragged, each joint goes no
faster than 40 degrees per second, takes about two thirds of a second to get
up to that speed and as long to stop, and stays inside the real arm's
calibrated range (`SLIDER_SPEED` and `SLIDER_ACCEL` in the script). It starts
folded at rest and a move back to rest is added when you stop, so the result plays on the real arm like any
other. The simulator runs it with `--exact` and makes those gentle moves
itself, a step each frame, because it also keeps the pretend arm out of the
table and out of itself, and only it knows where those are; the script then goes straight to
each pose it is sent, and saves that. A `#` line in the file's header says it was made this way.
`python streamer/test_record_sliders.py` checks it.

Move the arm, then press Ctrl-C to stop and save. Read-only: no torque, no
writes to the servos. Start with the arm folded in its rest position, and fold
it back before stopping if the recording will be played on the arm: playback
then ends at rest by itself.

## Play a recording on the real arm

```sh
streamer/play_on_arm.py                  # the newest recording
streamer/play_on_arm.py wave             # streamer/recordings/wave.txt
streamer/play_on_arm.py wave --speed 0.5 # half speed
```

The simulator's menu can start this too: open a recording there and click
**Play**.

This one drives the servos. Start with the arm folded in its rest position,
nothing in its way, and your hands off; it refuses to start from anywhere else,
because rest is the only place it can safely let go. With `--from-anywhere`,
which is what the simulator's menu uses, an arm that is not at rest is instead
folded to rest first: slowly, every joint together, with the goal waiting for
a slow joint, and put back where it was lying if it gets stuck. It then:

1. moves slowly to the pose the recording starts in (asking first if that is
   more than 15 degrees away),
2. plays the recording, with every joint capped at 120 degrees per second,
3. goes back to rest by retracing the path it took, slowing down as it arrives,
4. switches torque off only once it is back at rest, so the arm never drops.

| To | Do |
| --- | --- |
| Stop early and go back to rest | Press Ctrl-C once. The arm does not play the recording backwards: it folds straight to rest from where it is, slowly, every joint together. Only if something is in the way of that does it go back the way it came |
| Let go of the arm at once, wherever it is | Press Ctrl-C twice. The arm drops; use it if something is being squeezed |

It also heads back to rest by itself if a joint falls 15 degrees behind where
it was sent for a quarter of a second, which means something is in its way.

If the servos stop answering, it stops sending them anything and waits up to
two seconds. If they come back still holding the arm, it carries on back to
rest. If they come back with torque off, they restarted, which is what a dip
in the supply voltage does, and it says so. At the end it prints the supply
voltage before starting and the lowest reading during the move, and switches
torque off one servo at a time, naming any servo that did not confirm.

While it runs, every position it reads from the arm (60 a second) is also sent
to the socket in the format below, so the simulator shows where the arm really
is: the measured positions, not the goals it was sent. Nothing has to be
listening, and a failed send changes nothing for the arm. `--udp-port N`
changes the port.

`test_play_on_arm.py` runs all of this against a simulated arm, with no
hardware: `python streamer/test_play_on_arm.py`.

## Drive the arm from the simulator's sliders

`drive_arm.py` is what the simulator's **Edit servos** button starts; it is
not run by hand. The simulator sends it poses down a pipe and it moves the
real arm to them, every joint capped at 40 degrees per second, and the goal it
gives the servos waits for a joint that is slow or a supply that has sagged.
It uses the same safety rules as `play_on_arm.py`: it only starts from rest, it goes back
to rest the way it came before switching torque off, it heads back by itself
if a joint is blocked or the servos drop out, and Ctrl-C twice lets go at
once. It also goes back to rest if the simulator quits or crashes. Like
`play_on_arm.py` it sends the arm's measured positions to the socket.

`python streamer/test_drive_arm.py` runs all of this against a simulated arm.

Started by the simulator's menu, `drive_arm.py` and `play_on_arm.py` also
print `SUPPLY 4.8 3.9` twice a second (the supply voltage now, and its lowest
so far), which the menu shows while the motors are on, and `play_on_arm.py`
prints `AT 7.25 24.80` (seconds into the recording, and its length) for the
menu's progress bar. Neither is printed when they are run from a terminal.

## Stream to the simulator

From the project folder:

```sh
streamer/stream_angles.py live                               # arm -> socket, Ctrl-C to stop
streamer/stream_angles.py replay streamer/recordings/wave.txt  # recording -> socket, original timing, then back to rest
streamer/stream_angles.py replay streamer/recordings/wave.txt --loop
streamer/stream_angles.py listen                             # print what arrives, once a second
```

`live` samples at 120 Hz by default (`--hz N` to change) and is read-only.
`record.py` is `live` plus saving to a file, so the simulator can watch a
recording being made. `replay --speed 2` plays twice as fast. `--udp-port N`,
placed before the mode, changes the port for any of them.

`replay` ends by moving the arm back to rest, so the simulator finishes folded
up as the real arm does, and `--loop` starts each pass from there. Every joint
goes straight to the pose the recording started in, starting and stopping
gently and no faster than 60 degrees per second; a recording that did not
start at rest goes to the rest position below instead. These last samples are
worked out by `replay`, not measured, and `--speed` does not change them.
`--no-return` leaves them out and stops at the recording's last pose.

`replay --controls` is how the simulator's menu runs a replay. It then takes
commands on its standard input, one to a line (`pause`, `resume`, `speed 2`,
`loop 1`, `loop 0`, `seek 12.5` for 12.5 seconds into the recording), and
prints where it is about ten times a second as `AT 7.25 24.80 playing`:
seconds in, the recording's length, then `playing`, `paused` or `returning`.
It stops if whatever is sending the commands goes away.
`python streamer/test_replay_controls.py` checks all of that without the arm.

The simulator is `simulator/build/simulator`; see `simulator/README.md`.
`listen` stands in for it: run it in a second terminal to see the sample rate,
lost samples, latency and the current pose. It and the simulator cannot both
listen on the same port.

`replay` and `listen` need only Python; everything that touches the arm needs
LeRobot and the saved calibration.

## Rest position

The arm folded down, as read from the arm on 2026-12-05 at 21:25 under the
calibration saved at 18:35 that day. It is the known pose for checking that
the simulator matches the real arm.

| Joint | Encoder ticks | Streamed value |
| --- | ---: | ---: |
| shoulder_pan | 2079 | +1.6° |
| shoulder_lift | 870 | -94.2° |
| elbow_flex | 3034 | +96.7° |
| wrist_flex | 2857 | +78.7° |
| wrist_roll | 3030 | +86.4° |
| gripper | 2221 | 13% |

Shoulder lift and elbow rest against their end stops, so they read the same
every time. The other four are not held by anything and can differ by a few
degrees from one day to the next. `play_on_arm.py` only checks the first two.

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

## Tests

`python tests/run_tests.py`, from the project folder, runs all of these and the
simulator's own; see `simulator/README.md`. None needs the arm: the scripts
that drive the motors are run against simulated servos, with a clock that
runs as fast as the code can loop.

| Test | What it checks |
| --- | --- |
| `python streamer/test_stream_angles.py` | The sample format, keeping time, the way back to rest, reading a recording (and the broken ones it refuses), `replay` with `--speed`, `--loop` and `--no-return`, `listen` (rate, lost samples, latency), and the recorder's file |
| `python streamer/test_replay_controls.py` | `replay --controls`: pause, resume, speed, loop, seek |
| `python streamer/test_record_armed.py` | `record.py --armed` saves nothing before it is told to go, and leaves no file if it never is |
| `python streamer/test_record_sliders.py` | The pretend arm's speed and acceleration limits, its range, the return to rest, `--no-save` and `--exact` |
| `python streamer/test_play_on_arm.py` | `play_on_arm.py`, sixteen cases: a whole recording, Ctrl-C once and twice, the straight way home after Ctrl-C and what happens when it is shut, a blocked joint, servos that go silent or restart, an arm not at rest, a dead socket, the reports to the menu |
| `python streamer/test_drive_arm.py` | `drive_arm.py`, seventeen cases of the same kind, with the simulator going away and a sagging supply |
| `python streamer/test_demo.py` | The demonstration recording: starts and ends at rest, inside every joint's range and speed cap, clear of the table and of itself, and exactly what `make_demo.py` makes |
