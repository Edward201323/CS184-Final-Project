# simulator

Draws the SO-101 arm in a window and moves it with the joint angles the
streamer sends. It shows whatever arrives on the socket: the arm moved by
hand, a recording, or the arm playing a recording back.

Run the commands below from the project folder.

## Build

```sh
cmake -S simulator -B simulator/build
cmake --build simulator/build
```

Needs GLFW and TinyXML2 (`brew install glfw tinyxml2`), CMake and a C++17
compiler. macOS only: it uses the OpenGL 4.1 headers that ship with macOS, so
no loader such as GLAD is involved.

## Run

Start the simulator in one terminal:

```sh
simulator/build/simulator
```

Then send it angles from a second terminal, with any one of:

```sh
streamer/stream_angles.py replay streamer/recordings/jerkoff.txt --loop   # a recording, then back to rest; no arm needed
streamer/stream_angles.py live                                            # the arm, moved by hand
streamer/record.py NAME                                                   # the same, while saving it
streamer/play_on_arm.py NAME                                              # the arm playing a recording (drives the motors)
```

The camera is free to move, with the simulator window active:

| To | Do |
| --- | --- |
| Move forwards or backwards, the way the camera faces | W or S, or the up or down arrow |
| Move sideways | A or D, or the left or right arrow |
| Turn the camera where it stands | Drag with the left mouse button |

Esc or
closing the window quits. The title bar shows samples received per
second, frames per second, how old the newest sample was when a frame picked
it up, and how many samples were lost. The same figures are printed on exit.
The arm stays in its last pose when nothing is arriving.

## Options

| Option | What it does |
| --- | --- |
| `--pose P L E W R G` | Hold one pose and ignore the socket: shoulder pan, shoulder lift, elbow flex, wrist flex and wrist roll in degrees, then the gripper as 0 to 1 |
| `--view AZIMUTH ELEVATION` | Where the camera starts, in degrees around and above the arm (default `-55 17`) |
| `--screenshot FILE.png` | Save one frame and quit |
| `--after SECONDS` | With `--screenshot`: run this long first |
| `--dump-fk` | Print every link's transform for the pose and quit, without opening a window |
| `--port N` | UDP port to listen on (default 18400) |
| `--urdf FILE` | Robot description to load (default: `model/so101_new_calib.urdf`) |

For example, the real arm's rest position seen from the other side:

```sh
simulator/build/simulator --pose 1.6 -94.2 96.7 78.7 86.4 0.13 --view 125 20
```

## Check the forward kinematics

```sh
python simulator/check_fk.py
```

Compares where the simulator puts every link, at five poses, with the same
chain worked out separately in Python with NumPy and SciPy. They agree to
within 1e-9 m. Needs the simulator built; opens no window.

## How it works

All of it is this project's own code except window creation (GLFW) and XML
parsing (TinyXML2). There is no robotics or physics library.

| File | What it does |
| --- | --- |
| `src/math3d.h` | Vectors, 4x4 matrices, rotations, camera matrices |
| `src/stl.cpp` | Reads STL meshes (binary and ASCII) and smooths their normals across gentle edges |
| `src/urdf.cpp` | Reads the URDF: links, their meshes and colours, joints, limits |
| `src/kinematics.cpp` | Forward kinematics: joint angles in, every link's position out |
| `src/udp.cpp` | Non-blocking UDP receiver for the streamer's datagrams |
| `src/renderer.cpp` | OpenGL 4.1 shaders and drawing: see "How it is drawn" |
| `src/shapes.cpp` | Builds the platform and the ground plane |
| `src/png.cpp` | Writes screenshots |
| `src/main.cpp` | Options, the window and the frame loop |

Each frame takes everything waiting on the socket without ever waiting for
more, keeps the newest sample, computes the link positions and draws. Reading
the motors therefore never holds up drawing: the two run at their own rates,
in separate programs.

A link's position is its parent's, times the joint's fixed `origin`, times a
rotation about the joint's axis by the joint's angle. URDF `rpy` angles are
roll, pitch and yaw about the fixed axes, which as one matrix is
`Rz(yaw) * Ry(pitch) * Rx(roll)`.

## How it is drawn

The look follows NVIDIA Isaac Sim's default viewport: a robot on a grid floor
under soft studio light. Each frame is drawn in two passes.

1. **Shadow map.** The scene's depth as the main light sees it, 4096 x 4096.
2. **The picture.** The sky first, then every surface with physically based
   shading (the Cook-Torrance model with a GGX highlight, Smith masking and
   Schlick's Fresnel term):
   - the main light, with its shadow blurred over 6 mm by averaging 32 depth
     comparisons spread over a disc that is turned differently at every pixel;
   - light from the whole sky, both scattered and as a blurred reflection that
     includes two large studio lights;
   - an ACES filmic curve to fit bright light onto the screen, and 4x MSAA.

| Thing | How it is made |
| --- | --- |
| Arm | Colours from the URDF: white printed parts, black servos. Servos are glossier than printed parts (`roughnessOf` in `src/main.cpp`) |
| Platform | A rounded slab, 52 x 40 x 3 cm, built in code, its top at the base's lowest point |
| Ground | One large square with grid lines drawn in the shader, thin every 10 cm and bold every 50 cm, fading into the horizon |
| Sky | A gradient worked out per pixel from the view direction; reflections use the same one |

## Not done yet

- **The model is not matched to the real arm.** The five arm joints are shown
  exactly as measured, with no sign or zero correction, and the gripper's 0 to
  1 is spread over the URDF jaw's -10 to 100 degrees. The table for these
  corrections is in `src/main.cpp`. One visible effect: at the rest pose the
  model's gripper sinks 27 mm into the platform, which the real arm cannot do.

## The model

`model/` holds `so101_new_calib.urdf`, the SO-101 with the jaw gripper, and the
13 meshes it uses, from
[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)
(`Simulation/SO101`, commit `141aea7bcac2`), under the Apache 2.0 licence in
`model/LICENSE`. The meshes are unchanged. In the URDF only the colours were
changed, to white printed parts with black servos; a comment at its top says so.
The real arm is black with a white jaw. This arm is used as a leader but has the jaw gripper, not the
leader's handle and trigger, so the leader model in that repository is the
wrong one for it.
