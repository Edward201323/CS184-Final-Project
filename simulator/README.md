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

```sh
simulator/build/simulator
```

or, as an app that can be double-clicked, kept in the Dock and found with
Spotlight:

```sh
cmake --build simulator/build --target app      # makes simulator/build/SO-101 Simulator.app
simulator/tools/make_app.sh --install           # ... and puts a copy in /Applications
```

The app is the same simulator in a wrapper. It carries the model, the font
and the joint map inside it, and uses this project folder for the rest: the
scripts in `streamer/`, the recordings, and the `screenshots/` and `videos/`
folders. Things to know about it:

- **The first time it opens**, macOS asks whether "SO-101 Simulator" may
  access files in the folder the project is in (Desktop, for instance).
  Allow it: the recordings and scripts are there. Until you answer, no window
  appears. macOS may ask again after the app is rebuilt.
- **After rebuilding the simulator or moving the project folder**, run
  `simulator/tools/make_app.sh --install` again; the app holds a copy of the
  simulator as it was when the app was made.
- **It is for this Mac**: it needs GLFW and TinyXML2 from Homebrew and the
  Python the project was built with. Started from the Finder there is no
  shell to say which Python that is, so the simulator remembers the one that
  was first on the PATH when it was built (the one with LeRobot) and starts
  its scripts with that.
- Nothing is printed anywhere when it is started from the Finder; the menu's
  message box says what the terminal would.
- Its icon is drawn by `simulator/tools/make_icon.py`.

A panel docked on the right of the window does everything else. It is styled
after NVIDIA Isaac Sim's panels: its three sections (Source, Control,
Recordings) fold away when their headers are clicked. Over the 3D view, the
top left says what the on-screen arm is following, the top right shows frames
per second (and samples per second and latency while samples are arriving),
the bottom left shows which way the world's X, Y and Z axes point, and while
a recording plays a bar along the bottom shows how far through it is.

| Click | What happens |
| --- | --- |
| **Live arm** | The on-screen arm follows the real one: move a joint by hand and it moves with you. Read-only; the arm stays free |
| **Edit servos / move gripper** | One way to pose the arm, by its joints or by its gripper. It shows a slider per joint, and an orange ball at the gripper's tip. Drag a slider to turn that joint. Or drag the ball in the 3D view and the arm works out its own joint angles to keep the gripper on it (inverse kinematics), with the sliders showing them; scroll while dragging to push the ball away or pull it nearer, and use the Front, Side and Top views to move it straight. The ball turns red, and the panel says how far short the gripper is, while it is somewhere the arm cannot reach. With **Move the real arm** ticked under the button (the default), it first switches the real arm's motors on, and both the sliders and the ball drive the real arm, at no more than 40 degrees a second; **Done** folds the arm away and switches the motors off. Unticked, they only pose the arm on screen, the real arm is not touched, and the arm on screen is kept out of the table and out of itself |
| **+ New recording** | Opens a page with a name box, **Start** and a **Use the real arm** switch. The box starts with a free name such as `take-01`; click it to type your own. On: records the real arm as you move it by hand, read-only. Off: six sliders move a pretend arm on screen and that is recorded, with the real arm untouched; the orange ball of **Edit servos / move gripper** is there too, so a motion made by dragging the gripper about can be recorded. Either way **Start** begins a count of 3, 2, 1 in the middle of the view, and nothing is saved until it reaches zero; with the real arm the screen already follows the arm during the count. **Cancel** or Esc calls it off. While it records, a red **REC** marker with a running clock shows at the top of the view. **Stop and save**, or Space, ends it: the box then says "Recording stopped. Saved NAME" with its length, and it is saved as `streamer/recordings/NAME.txt` and joins the list. A slider recording first takes the arm on screen back to rest, with the marker reading "Finishing...". A recording made with the sliders starts and ends folded at rest and stays within what the real arm can reach, so it can be played on the real arm |
| A name under **Recordings** | Each name has its length beside it, in minutes and seconds. Clicking one opens that recording's own page. **Play** plays it on the real arm, with the on-screen arm following; switch **Move the real arm** off and Play moves only the on-screen arm (the switch is locked while something is playing). On screen only, **Speed** (0.25x to 2x) and **Loop** set how it plays and can be changed while it does; a bar shows how far it has got, and clicking or dragging on the bar jumps there; **Pause** holds it and **Resume** carries on. Its name is in a box: click the box, or **Rename**, and type a new one (Enter or **Save name** to keep it, Esc or **Cancel** to put the old one back). **Delete** removes the file, after asking. **< Back** returns to the list. The list shows eight recordings at a time: turn the mouse wheel over it to scroll |
| **Stop** | Stops a live view or an on-screen playback. The arm stays where it was |
| **Home**, **Front**, **Side**, **Top** at the foot of the panel | Put the camera in a fixed place: where it started, in front of the arm, at its side, or straight above. Each is the same every time, so pictures taken from one can be compared |
| **Save a picture of the view** | Saves the 3D view, without the panel or the words over it, as `screenshots/so101-DATE-TIME.png` in the project folder. The file's name shows over the view for a moment |
| **Record video** | Starts recording a video of the whole simulator window, panel included; the button turns blue and reads **Stop video**, and the window's title bar shows how long it has run. Click it again to stop: the video is saved as `videos/so101-DATE-TIME.mp4` in the project folder, and its name and length show over the view. Only the simulator's own window is in it, at up to 60 pictures a second, so macOS does not ask for permission to record the screen. Closing the simulator while one is running saves it. Resizing the window, or moving it to a screen with a different sharpness, ends it, because a video cannot change size |

The box at the top of the panel says what is happening, or how the last thing
ended, for example that the arm is not plugged in; anything that needs a
second look is in amber. While the real arm is being driven the on-screen arm keeps
showing where the real arm actually is, not where it was told to go, and what
the driving script says is also printed in the terminal as `[arm] ...`. Under
the box, **Supply** shows the arm's supply voltage as it is now and at its
lowest since the motors came on. It turns amber below 4.2 V: the servos cut
out below 4.0 V, and a supply that sags that far is what has made the arm let
go in the past.
`simulator/build/simulator --live` and `--play NAME` start with a source
already picked.

**Edit servos and a recording's Play drive the motors.** Each asks for a
second click first; keep your hands clear after it. If the arm is not folded
in its rest position, it first switches the motors on where the arm lies and
folds it to rest, slowly, every joint together. A recording that does not
start at rest is then reached by a second slow move. If the arm gets stuck
while folding, it is put back where it was lying and let go there. Both end
by going back to rest and only then switching the
motors off, and they do that too if a joint cannot follow, or if you close the
window or the simulator stops for any reason: the arm is never left held up
and never dropped. Closing the window once folds the arm away and then quits;
closing it twice quits at once and the arm still folds itself away. Ctrl-C
twice in the terminal is the one thing that lets go of the arm where it is.
The message at the end says plainly whether the arm got back to rest.

This arm's motors are geared to be moved by hand and its 5 V supply sags when
they work hard, so in Edit servos the goal waits for the arm: a joint that is
slow, because it is lifting the arm or the voltage has dropped, is given time
rather than treated as blocked. A joint that stops altogether on the way back
is tried again twice, after a pause, before the arm is let go. A stronger 5 V
supply is still the real cure for an arm that struggles.
Each Edit servos session is also written to `streamer/drive_arm.log`.

Behind a click the simulator starts one of the scripts in `streamer/`, the
same ones you can run yourself, and only one at a time, so only one program
uses the arm's serial port:

| Menu item | Script |
| --- | --- |
| Live arm | `stream_angles.py live` |
| Play, with Move the real arm off | `stream_angles.py replay --controls`, sent pause, speed, loop and seek through a pipe |
| + New recording, with the real arm | `record.py --armed`, sent "go" through a pipe when the countdown ends |
| + New recording, with the sliders | `record_sliders.py --exact`, sent through a pipe the pose the simulator has moved the pretend arm to |
| Edit servos / move gripper, with Move the real arm on | `drive_arm.py`, sent the pose the sliders show through a pipe, whether a slider or the ball set it |
| Edit servos / move gripper, with it off | `record_sliders.py --no-save --exact`, sent the pose the simulator has moved the pretend arm to |
| Play, with Move the real arm on | `play_on_arm.py --from-anywhere`, with the menu's clicks standing in for its Enter and Ctrl-C |

Starting one from a second terminal still works.

The camera is free to move, with the simulator window active. A press that
starts on the menu is a click for the menu; anywhere else it moves the camera.
While a name is being typed the keys go to the name, not the camera, and Esc
leaves the name instead of quitting. A name box edits like any text box: click
to place the cursor, drag or hold Shift with the arrow keys to select, double
click for a word, Cmd-A for all of it, type or paste (Cmd-V) over a selection,
Cmd-C and Cmd-X to copy and cut, Option with the arrows or Backspace for a
word at a time. **Rename** selects the whole name, ready to be typed over:

| To | Do |
| --- | --- |
| Move forwards or backwards, the way the camera faces | W or S, or the up or down arrow |
| Move sideways | A or D, or the left or right arrow |
| Turn the camera where it stands | Drag with the left mouse button. The pointer is hidden and stays put while you drag |
| Move the gripper's target | With **Edit servos / move gripper** on, or while recording with the sliders, drag the orange ball; scroll while dragging for nearer or further |
| Jump to a fixed view | R for where the camera started, 1 for the front, 2 for the side, 3 for the top |
| Save a picture of the 3D view | P. Shift-P saves the whole window, panel included |
| Record a video of the window | V to start, V again to stop and save |
| Play, pause or carry on | Space. On a recording's page it does what **Play** does; while a recording plays on screen it pauses and resumes; while the real arm plays one it does what **Stop: back to rest** does |
| Stop a recording being made | Space, the same as **Stop and save** |
| Delete a recording | Delete or Backspace on its page, then Enter to confirm or Esc to keep it |

Esc says no to a question the menu is asking and calls off a recording's countdown; otherwise Esc or
closing the window quits. The pictures are not compressed, so each is about
10 MB; `screenshots/` and `videos/` are ignored by git. A video is H.264 in
an .mp4, which QuickTime, iMovie and a browser all play; a minute of it is
about 20 MB on an ordinary screen and several times that on a Retina one.
The squeezing is done by macOS's own encoder (`src/video.mm`, the one file
of Objective-C++), the only part of a video that is not the project's code. The title bar shows samples received per
second, frames per second, how old the newest sample was when a frame picked
it up, and how many samples were lost. The same figures are printed on exit,
with the median frame time, its 95th percentile and the longest frame.
The arm stays in its last pose when nothing is arriving.

## Options

| Option | What it does |
| --- | --- |
| `--live` | Start following the real arm at once, as the menu's Live arm button does |
| `--play NAME` | Start playing `streamer/recordings/NAME.txt` at once, as clicking it does |
| `--click X Y` | Pretend the mouse was clicked at that point of the window. Can be given several times; the clicks then come 1.5 seconds apart, the first after 1 second. For testing the menu |
| `--type TEXT` | Pretend TEXT was typed, then Enter, once the pretend clicks are done. In it `<` is Backspace, `^` is select all, `[` is the left arrow and `{` is Shift with the left arrow. For testing the menu |
| `--drag X0 Y0 X1 Y1` | Pretend the mouse was pressed at the first point, dragged to the second over about a second, and let go. Can be given several times; comes after the pretend clicks. For testing the gripper's target |
| `--check-table NAME` | Say whether a recording ever puts the model of the arm into the table, and quit without opening a window. NAME is a recording's name or its file |
| `--check-self NAME` | The same, for one part of the model of the arm going into another. See "The arm itself" below |
| `--check-ik N` | Try the inverse kinematics on N random poses, print how close it gets, and quit without opening a window. See "Inverse kinematics" below |
| `--press KEYS` | Pretend these shortcut keys were pressed, 1.5 seconds apart, once the pretend clicks and drags are done: `r`, `1`, `2`, `3`, `p` and a space as themselves, `P` for Shift-P, `<` for Delete, `!` for Enter, `~` for Esc. For testing the menu |
| `--do "STEP; STEP; ..."` | Work the menu from a list of steps, for testing: `click-on LABEL`, `slide LABEL F`, `seek F`, `key NAME`, `focus N`, `type TEXT`, `click X Y`, `drag X0 Y0 X1 Y1`, `dragball DX DY`, `scroll N`, `wait SECONDS`, `state FILE`, `shot FILE.png`, `close`, `quit`. `state FILE` writes what the menu shows and holds as `name=value` lines. The simulator exits with 3 if a step could not be done. See "Tests" |
| `--frame-log FILE.csv` | Write one line per frame, for plotting: see "Frame log" below |
| `--screenshots DIR` | Where the P key saves its pictures (default: `screenshots/` in the project folder) |
| `--videos DIR` | Where the V key saves its videos (default: `videos/` in the project folder) |
| `--scroll N` | Pretend the mouse wheel was turned N notches over the list of recordings (negative scrolls down). For testing the menu |
| `--streamer DIR` | Folder holding `stream_angles.py`, `drive_arm.py` and `recordings/` (default: `streamer/`) |
| `--pose P L E W R G` | Hold one pose and ignore the socket (no menu): shoulder pan, shoulder lift, elbow flex, wrist flex and wrist roll in degrees, then the gripper as 0 to 1 |
| `--view AZIMUTH ELEVATION` | Where the camera starts, in degrees around and above the arm (default `-55 17`) |
| `--screenshot FILE.png` | Save one frame and quit |
| `--after SECONDS` | With `--screenshot`: run this long first |
| `--dump-fk` | Print every link's transform for the pose and quit, without opening a window |
| `--camera EX EY EZ LX LY LZ FOV` | Put the camera at E looking at L, in metres, with this vertical field of view in degrees. For matching a photo; overrides `--view` |
| `--port N` | UDP port to listen on (default 18400) |
| `--urdf FILE` | Robot description to load (default: `model/so101_new_calib.urdf`) |
| `--joint-map FILE` | Table matching measured values to the model's joints (default: `joint_map.txt`) |

For example, the real arm's rest position seen from the other side:

```sh
simulator/build/simulator --pose 1.6 -94.2 96.7 78.7 86.4 0.13 --view 125 20
```

## Frame log

```sh
simulator/build/simulator --frame-log frames.csv
```

writes one line for every frame drawn until the simulator quits:

| Column | What it is |
| --- | --- |
| `t_s` | When the frame started, in seconds since the simulator did |
| `frame_ms` | From this frame's start to the next one's: the frame time. 1000 divided by it is the frame rate at that moment |
| `work_ms` | How long the program itself spent on the frame (reading the socket, kinematics, handing the drawing to OpenGL, the menu) before it waited for the screen. The graphics card's own time is not in it |
| `sample_seq` | The sequence number of the sample the frame drew, if a new one had arrived; empty if not |
| `sample_age_ms` | How old that sample was when the frame picked it up: the time since the streamer stamped it, which for the live arm is just before the motors were read |

## Tests

From the project folder:

```sh
python tests/run_tests.py
```

builds the simulator and runs every test in the project, the streamer's
included: about two minutes, no arm needed. Nothing in it touches
the real arm, the serial port or your recordings; the scripts that drive the
motors are run against simulated servos. Simulator windows open and close
during the last part; `python tests/run_tests.py --no-menu` skips that part.

| Suite | Command by itself | What it checks |
| --- | --- | --- |
| Unit tests | `simulator/build/simulator_tests` | Everything that needs no window, in C++ (`tests/unit_tests.cpp`): the vector and matrix code, the STL and URDF loaders including broken files, forward kinematics against textbook formulas, the inverse kinematics solver and its limits, the distance fields and the check that keeps the arm out of itself, the joint map, the socket (parsing, lost and unreadable samples), the PNG writer (decoded back, checksums included), the shapes, and starting, stopping and talking to another program |
| Forward kinematics | `python simulator/check_fk.py` | Every link's position against the same chain worked out in NumPy and SciPy |
| Inverse kinematics | `simulator/build/simulator --check-ik 1000` | Random targets, followed and jumped to; see "Inverse kinematics" |
| Menu | `python simulator/test_menu.py` | Every feature of the menu, in the real simulator: the main page, views, pictures, the frame log, playing on screen (pause, speed, seek, loop), renaming and the name box's editing keys, deleting, the scrolling list, recording by hand and with the sliders (countdown, REC, stop, cancel), Edit servos / move gripper on screen and on the arm, the table and the arm itself, playing on the arm, closing the window with the motors on, Live arm, what is said when a script fails, the command line's options, and the picture itself |
| Streamer | `python streamer/test_*.py` | See `streamer/README.md` |

The menu test drives the simulator with `--do`, a list of steps that work the
menu by its labels, and reads back what the menu shows from files the
simulator writes when a step says `state`:

```sh
simulator/build/simulator --do "click-on demo; click-on Move the real arm; click-on Play; wait 3; state /tmp/now.txt; key space; wait 1; quit"
```

`--help` lists the steps. `python simulator/test_menu.py playback` runs only
the scenarios with "playback" in their name, and `-v` lists every check.
Recording a video is one of the scenarios; the app wrapper is not tested by
`tests/run_tests.py`.
Each scenario runs in a folder of its own with made-up recordings and
stand-ins for the scripts in `streamer/`; the stand-ins run those scripts'
real code against pretend servos.

Not covered by any test, because they need a person or the hardware: a real
mouse (hovering, dragging a slider or the playback bar, placing the cursor in
a name by clicking, double click), the clipboard keys, a real scroll wheel,
the real arm and its supply, and `tests/servo-check/`.

## The table

The arm on screen cannot be moved into the platform it stands on, or into the
ground beside it. This covers everything that moves a pretend arm: **Edit
servos / move gripper** with **Move the real arm** unticked, and recording
with the sliders. A slider that would push the arm into the table stops, and
goes back to where the joint is; the gripper's ball can be dragged onto the
table but the arm will not follow it through. "The table is in the way" shows
over the view when that happens. From the rest position, for example,
Shoulder lift will not go up by itself, because that swings the folded
gripper down into the table: open the elbow first, or drag the ball.

How it works: for each link, about 160 corner points of its meshes are picked
once at startup, the points that stick out furthest in each direction
(`outermostPoints` in `src/stl.cpp`). The first part of a solid to cross a
flat surface is always such a point, so testing those points against the
table's height is enough. The pretend arm is moved by the simulator one small
step per frame, with the same speed and acceleration limits as before, and a
step is only taken if it leaves every point above the table, or at least no
deeper than it was. When a whole step is refused, the joints' moves are tried
one at a time, so the arm slides along the table instead of stopping dead.
The solver for the ball works under the same rule. So does the check of the
arm against itself: see "The arm itself" below.

The real arm is not held back in the same way: live view and playback are
unchanged, and with **Move the real arm** ticked the arm is sent the pose
asked for and takes its own path there. The ball's solver still refuses a
pose that the model says is in the table, but the model is only matched to
the real arm to within a few centimetres at the gripper, so do not rely on it
to keep the real gripper off the real table.

```sh
simulator/build/simulator --check-table NAME
```

puts every pose of a recording through the model and says whether the arm is
ever in the table, and by how much, without opening a window. A recording
made by hand can show a fraction of a millimetre, which is the model not
matching the real arm exactly.

## The arm itself

The arm on screen cannot be moved into itself either: the gripper will not go
through the base, nor the forearm through the shoulder. This covers the same
things as the table does and works by the same rule, a step being taken only
if it leaves the arm clear of itself or at least no deeper in, with the joints
tried one at a time when a whole step is refused. "The arm is in its own way"
shows over the view when a slider is stopped by it. For example, open the
elbow, lift the shoulder, and fold the elbow right back: it stops part of the
way, with the gripper against the base.

How it works (`src/selfcollision.cpp`): once at startup each link's meshes are
turned into a distance field, a grid of 1 mm cells that holds how far each
cell is from the link's surface, negative inside it. The cells the surface
passes through are marked first. The cells that can be reached from the edge
of the grid without crossing a marked one are outside, and all the rest are
inside, so a hollow part such as a servo's case is solid all the way through.
One sweep along each axis (Felzenszwalb and Huttenlocher's distance transform)
then fills in the distances. Each link also gets points all over its surface,
one for every 2 mm cube the surface passes through. To test a pose, each
link's points are moved into each other link's frame and looked up in its
field: the lowest value found is how near the two links are, or how far one
is into the other. The points are kept in bunches 12 mm across, and a whole
bunch is skipped when its middle is too far from the other link for any point
in it to matter, which is nearly always. A test takes 10 to 20 microseconds;
building the fields takes about 40 ms at startup, every link on a thread of
its own. The fields are good to about a millimetre, so the arm is kept a
millimetre and a half from itself.

Two things are allowed for:

- **Neighbouring links are not compared.** Two links with a joint between
  them touch at the joint always, and the joint's limits are what keep the
  rest of them apart. That leaves 15 pairs of the arm's 7 links.
- **The model is not the arm exactly.** At rest it shows the gripper about
  4 mm inside the shoulder, though the real arm does rest in that pose. So
  the pose the arm starts in, when the sliders appear, is taken as one it can
  be in: however much two links overlap there, those two are let off that
  much, and half a millimetre more, for as long as those sliders are up.

The real arm is not held back, just as with the table: live view and playback
are unchanged, and with **Move the real arm** ticked only the ball's solver
refuses a pose the model says is inside itself.

```sh
simulator/build/simulator --check-self NAME
```

does for the arm and itself what `--check-table` does for the table, and
names the two links that come nearest. It takes the recording's first pose,
which is the arm at rest, as one the arm can be in.

## Inverse kinematics

Forward kinematics takes joint angles and gives where every link is. Inverse
kinematics goes the other way: given where the gripper should be, it finds
joint angles that put it there. `src/ik.cpp` does it with no library, by
damped least squares on the Jacobian:

1. Work out where the gripper's tip is now (forward kinematics), and the
   straight line from there to the target.
2. For each joint, work out which way the tip moves when that joint turns a
   little: the joint's axis crossed with the line from the joint to the tip.
   Those directions, one per joint, are the Jacobian.
3. Find the smallest set of turns that moves the tip along the line to the
   target. Damping keeps the turns small when the arm is nearly straight and
   no turn helps much, so a target out of reach makes the arm stretch towards
   it instead of thrashing.
4. Take a small step, keep every joint inside its limits, and repeat. A
   step is only taken if it leaves the tip no further from the target; if a
   joint stopped at its limit spoils it, half the step is tried instead.

The tip is the point between the jaws that the URDF marks as
`gripper_frame_link`. Four joints move it: shoulder pan, shoulder lift, elbow
and wrist flex. That is one more than a point in space needs, and the spare
freedom is used to ease each joint towards the middle of its travel. Wrist
roll and the jaw are left to their sliders. The limits are the same calibrated
ranges the sliders have.

While the ball is dragged the solver starts each frame from the pose it found
the frame before, so the arm follows smoothly, but it can be led into a shape
where a joint is against its limit and the ball is out of reach though another
shape would reach it. When the ball is let go like that, the solver is run
again from a spread of other starting shapes and the first that reaches is
used. That is done for the arm on screen only: for the real arm a change of
shape would be a large move nobody asked for, so the ball just goes back to
the gripper. The arm is kept out of the table and out of itself (see "The
table" and "The arm itself" above).

```sh
simulator/build/simulator --check-ik 1000
```

tries it without a window, on 1000 random cases of each kind, with the
URDF's own joint limits. In the last run it kept a moving target within 1 mm
all the way in 97.9% of cases, reached a far-off target in 67.7% from the
starting shape alone and in 99.9% once other starting shapes were tried, and
never left a joint outside its limits. The targets are places the gripper is
at in some random pose, so every one can be reached.

## Check the forward kinematics

```sh
python simulator/check_fk.py
```

Compares where the simulator puts every link, at five poses, with the same
chain worked out separately in Python with NumPy and SciPy. They agree to
within 1e-9 m. Needs the simulator built; opens no window.

## How it works

All of it is this project's own code except window creation (GLFW) and XML
parsing (TinyXML2). There is no robotics, physics or user-interface library:
the menu is drawn by `src/ui.cpp`, and its letters come from a picture of the
Open Sans font (the one Isaac Sim's menus use, under the SIL Open Font License
in `assets/OpenSans-LICENSE.txt`), made once by `tools/make_font.py`.

| File | What it does |
| --- | --- |
| `src/math3d.h` | Vectors, 4x4 matrices, rotations, camera matrices |
| `src/stl.cpp` | Reads STL meshes (binary and ASCII), smooths their normals across gentle edges, and picks the corner points used to keep the arm out of the table |
| `src/urdf.cpp` | Reads the URDF: links, their meshes and colours, joints, limits |
| `src/kinematics.cpp` | Forward kinematics: joint angles in, every link's position out |
| `src/ik.cpp` | Inverse kinematics: where the gripper should be in, joint angles out |
| `src/selfcollision.cpp` | Keeps the arm out of itself: a distance field for each link, and how near any two links are in a pose |
| `src/jointmap.cpp` | Reads `joint_map.txt` |
| `src/udp.cpp` | Non-blocking UDP receiver for the streamer's datagrams |
| `src/renderer.cpp` | OpenGL 4.1 shaders and drawing: see "How it is drawn" |
| `src/shapes.cpp` | Builds the platform, the ground plane and the ball that marks the gripper's target |
| `src/ui.cpp` | The menu: rectangles, text and buttons drawn over the 3D view |
| `src/process.cpp` | Starts and stops the streamer the menu asks for, and reads what it prints |
| `src/png.cpp` | Writes screenshots |
| `src/video.mm` | Records videos of the window, through macOS's H.264 encoder |
| `tools/make_app.sh` | Wraps the built simulator as `SO-101 Simulator.app` |
| `tools/make_icon.py` | Draws the app's icon from a picture of the arm (only needed to change it) |
| `tools/make_font.py` | Draws the menu's letters into `assets/font.pgm` (only needed to change the font) |
| `src/main.cpp` | Options, the window and the frame loop |
| `tests/unit_tests.cpp` | The unit tests, built as `simulator_tests` |
| `test_menu.py` | The menu's tests, which run the real simulator |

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

## Matching the model to the arm

`joint_map.txt` turns each measured value into the model's joint angle:

```
model angle in degrees = offset + scale * measured
```

It has one line per joint and is read when the simulator starts, so changing
it needs no rebuild. A scale of -1 reverses a joint; the offset moves its
zero. Live samples, replayed samples and `--pose` all pass through it, and
`check_fk.py` reads the same file.

What is in it, and why:

| Joint | Scale | Offset | Where it comes from |
| --- | ---: | ---: | --- |
| shoulder_pan | 1 | 0 | Direction checked against a photo from above; zero not measured |
| shoulder_lift | 1 | -8.5 | Fitted to a side photo, to about 3 degrees |
| elbow_flex | 1 | -6.4 | Fitted to a side photo, to about 3 degrees |
| wrist_flex | 1 | 2 | Fitted to a side photo, to about 5 degrees |
| wrist_roll | 1 | 15 | Fitted to a side photo, to about 15 degrees |
| gripper | 122.2 | -10 | Calibrated travel is 122.2 degrees; the model's jaws meet within 2 mm at -10 |

Every scale is +1: LeRobot's own kinematics feeds its calibrated degrees into
this same URDF without reversing anything, and the photos agree. The offsets
exist because both the URDF and the calibration put zero at the middle of a
joint's travel, but the calibration's middle is the middle of however far the
joint was swept by hand, and wrist roll's zero is wherever the wrist was when
the calibration started.

The fit: the arm was photographed from the side, its joints were read at that
moment, and the model was drawn at those readings from the photo's viewpoint
(`--camera`) with different offsets until the two pictures agreed. Without the
offsets the model's gripper is 27 mm under the table at the rest pose; with
them it rests on it. The camera position was itself estimated by eye, which
is what limits the accuracy.

## Not done yet

- The match to the real arm rests on one photo of one pose, and shoulder
  pan's zero was not measured. See "Matching the model to the arm".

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
