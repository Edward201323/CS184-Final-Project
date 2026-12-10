# SO-101 Simulator

A real-time 3D mirror of a physical robot arm. Move the real SO-101 arm by hand
and the rendered one follows, at about 109 frames a second and about 5 ms behind
the servos. The renderer, kinematics and menu are written from scratch in C++
and OpenGL, with no robotics, physics or UI library.

Final project for CS 184 (Computer Graphics) at UC Berkeley, Fall 2026. The arm
is a 3D-printed SO-101 with six Feetech STS3215 servos, built for the project.
The [final report](https://edward201323.github.io/CS184-Final-Project/) has the
method, the measurements and the references.

## The real arm beside the simulator

**The motors play a recording.** The simulator shows where the arm actually is,
read back from the servos, not where it was told to go.

![The real arm playing a recorded motion on the left, the simulated arm tracking it on the right](readme/real_arm_driven_by_simulator.gif)

**The arm is moved by hand.** The simulator follows live.

![A hand moving the real arm on the left, the simulated arm following on the right](readme/real_arm_moved_by_hand.gif)

## Features

- **Live mirror.** A Python script reads all six servos 120 times a second and
  sends the angles over a local UDP socket. The simulator drains the socket once
  a frame and never waits on it, so reading and drawing run at their own rates.
- **Recording.** Record a motion by moving the arm by hand, or with no arm at
  all by dragging on-screen sliders. A 3-2-1 countdown starts it and a REC
  clock runs while it records.
- **Replay on screen.** Play any recording at its original timing, with pause,
  speed from 0.25x to 2x, loop, and a bar to seek. Recordings can be renamed
  and deleted from the menu.
- **Replay on the real arm.** The motors play a recording back while the screen
  tracks the arm.
- **Posing by joint or by gripper.** One slider per joint, and an orange ball at
  the gripper's tip. Drag the ball and inverse kinematics solves the joint
  angles: damped least squares on the Jacobian, inside the joint limits, with
  restarts from other arm shapes when a drag ends out of reach.
- **Table limit.** The on-screen arm cannot be pushed through its platform. It
  tests about 160 outermost mesh points per link against the table and slides
  along it instead of stopping dead.
- **Self-collision limit.** Nor can it be pushed through itself. Each link is
  turned into a 1 mm grid of distances once at startup, and points on every
  other link are looked up in it, so the gripper folded towards the base stops
  against it.
- **Driving the real arm.** The sliders and the ball can move the physical arm,
  capped at 40 degrees a second. It folds back to rest before the motors switch
  off, including when the window is closed or a joint cannot follow, and the
  menu shows the live supply voltage.
- **Camera and capture.** A free camera (drag, W A S D), four fixed views, PNG
  screenshots, and H.264 video of the window.
- **Measurement and tests.** A per-frame log for plotting, and 12 test suites
  that need no arm; the menu tests drive the real simulator by its button
  labels.

## How it is built

```
servos ──serial──> streamer (Python) ──UDP──> simulator (C++, OpenGL 4.1)
```

![The simulated SO-101 arm reaching over its platform, with soft shadows on a grid floor](readme/render.jpg)

| Part | Written for this project |
| --- | --- |
| Loading | URDF and STL parsers, with normals smoothed across gentle edges |
| Kinematics | Forward kinematics, which agrees with a NumPy/SciPy reference to under a nanometre, and the inverse kinematics solver |
| Rendering | Cook-Torrance GGX shading, a 4096 x 4096 shadow map with 32-tap soft shadows, sky lighting and reflections, a grid floor drawn in the shader, ACES tone mapping, 4x MSAA |
| Menu | An immediate-mode UI with its own font atlas, text boxes and sliders |
| Extras | PNG writer, video capture of the window, a scriptable test driver |

Borrowed: GLFW for the window, TinyXML2 for XML parsing, macOS's H.264 encoder,
[LeRobot](https://github.com/huggingface/lerobot) for reading and calibrating
the servos, and the arm's model from
[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)
(Apache 2.0).

## Measured

On a MacBook Pro (M5 Pro), drawing 398,884 triangles at 2560 x 1600 with full
shading, shadows and 4x MSAA. The scripts and raw data are in `measurements/`.

| Measure | Result |
| --- | --- |
| Frame rate | 109 fps median over three 46-second replays |
| Servo read, all six | 1.1 ms median |
| Sample rate | 120 per second, no failed read |
| Reading to frame | 5.4 ms median |
| Forward kinematics | within 1e-9 m of the NumPy/SciPy reference |
| Inverse kinematics | 99.9% of 1,000 random reachable targets reached |

## Try it

macOS only. No arm is needed: a demo recording comes with the project.

```sh
brew install cmake glfw tinyxml2
cmake -S simulator -B simulator/build && cmake --build simulator/build
simulator/build/simulator --play demo
```

Drag to look around, W A S D to move, and 1, 2, 3 for the fixed views.

```sh
python tests/run_tests.py    # 12 suites, about two minutes, no arm needed
```

## More detail

- [`simulator/`](simulator/README.md): how everything works and is drawn, every option, the tests
- [`streamer/`](streamer/README.md): the socket and recording formats, and the scripts that drive the motors
- [`tests/servo-check/`](tests/servo-check/README.md): the first hardware checks
