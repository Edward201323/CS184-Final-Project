# SO-101 Simulator

A real-time 3D mirror of a physical robot arm. Move the real SO-101 arm by hand
and the rendered one follows, at about 109 frames a second and about 5 ms behind
the servos. The renderer, kinematics and menu are written from scratch in C++
and OpenGL, with no robotics, physics or UI library.

![The simulated SO-101 arm reaching over its platform, with soft shadows on a grid floor](readme/render.jpg)

Final project for CS 184 (Computer Graphics) at UC Berkeley, Fall 2026. The arm
is a 3D-printed SO-101 with six Feetech STS3215 servos, built for the project.

## What it does

- **Live mirror.** A Python script reads the six servos 120 times a second and
  sends the angles over a local UDP socket. The simulator drains the socket once
  a frame and never waits on it, so reading and drawing run at their own rates.
- **Record and replay.** Record a motion by hand, or with on-screen sliders and
  no arm at all, then play it back on screen or on the real arm.
- **Inverse kinematics.** Drag a ball at the gripper and the arm solves its own
  joint angles (damped least squares on the Jacobian, with joint limits).
- **Table limit.** The on-screen arm cannot be pushed through the platform it
  stands on; it slides along it instead.
- **Driving the real arm.** Sliders and the gripper ball can move the physical
  arm, with speed caps and a return to rest before the motors switch off.

## How it is built

```
servos ──serial──> streamer (Python) ──UDP──> simulator (C++, OpenGL 4.1)
```

| Part | Written for this project |
| --- | --- |
| Loading | URDF and STL parsers |
| Kinematics | Forward kinematics, which agrees with a NumPy/SciPy reference to under a nanometre, and the inverse kinematics solver |
| Rendering | Cook-Torrance GGX shading, a 4096 x 4096 shadow map with 32-tap soft shadows, sky lighting and reflections, ACES tone mapping, 4x MSAA |
| Menu | An immediate-mode UI with its own font atlas, text boxes and sliders |
| Extras | PNG writer, video capture of the window, a scriptable test driver |

Borrowed: GLFW for the window, TinyXML2 for XML parsing, macOS's H.264 encoder,
[LeRobot](https://github.com/huggingface/lerobot) for reading and calibrating
the servos, and the arm's model from
[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)
(Apache 2.0).

## Try it

macOS only. No arm is needed: a demo recording comes with the project.

```sh
brew install cmake glfw tinyxml2
cmake -S simulator -B simulator/build && cmake --build simulator/build
simulator/build/simulator --play demo
```

Drag to look around, W A S D to move, and 1, 2, 3 for the fixed views.

```sh
python run_tests.py    # 12 suites, about two minutes, no arm needed
```

## More detail

- [`simulator/`](simulator/README.md): how everything works and is drawn, every option, the tests
- [`streamer/`](streamer/README.md): the socket and recording formats, and the scripts that drive the motors
- [`servo-check/`](servo-check/README.md): the first hardware checks

Frame rate and latency were measured on a MacBook Pro (M5 Pro).
