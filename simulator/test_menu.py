#!/usr/bin/env python3
"""Check the simulator's menu from end to end. Needs no arm; takes about two minutes.

    python simulator/test_menu.py            # everything
    python simulator/test_menu.py playback   # only the scenarios whose name contains "playback"
    python simulator/test_menu.py -v         # list every check, not only the ones that fail

Each scenario starts the real simulator with `--do`, a list of steps that work
the menu by its labels ("click-on Play", "slide Elbow 0.3", "key space"), and
has it write what the menu shows and holds to a file at chosen moments
("state NAME"). The checks are made on those files, on what the simulator
prints, and on the files it leaves behind.

Nothing here touches the real arm or the project's own recordings. Every
scenario gets a folder of its own, holding recordings made up for it and
stand-ins for the scripts in streamer/. The stand-ins run the real code of
those scripts (the recorder, the replay, play() and drive()) against pretend
servos, so the motors' side of the menu is exercised too.

Simulator windows open and close while this runs; leave them alone.
"""

import concurrent.futures
import math
import os
import pathlib
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import traceback
import zlib

HERE = pathlib.Path(__file__).resolve().parent
STREAMER = HERE.parent / "streamer"
SIMULATOR = HERE / "build" / "simulator"
sys.path.insert(0, str(STREAMER))
import play_on_arm as P  # noqa: E402
import stream_angles as A  # noqa: E402
import test_play_on_arm as T  # noqa: E402

REST = P.to_angles(P.rest_pose(T.CAL), T.CAL)  # the pretend arm's rest, in a sample's units
PAN, LIFT, ELBOW, WRIST, ROLL, GRIPPER = range(6)
VIEWS = "Home (R)|Front (1)|Side (2)|Top (3)|Save a picture of the view (P)|Record video (V)"  # at the foot of every page
LOOKED_AT = (0.07, 0.0, 0.12)  # the point the camera's fixed views look at


# ---- The folders the scenarios run in ----

STAND_INS = {
    # The real stream_angles.py, reading pretend servos instead of opening the serial port.
    "stream_angles.py": """
import sys
sys.path.insert(0, {streamer!r})
import stream_angles as S
import test_record_armed as R
S.open_bus = lambda port, handshake=False: (R.PretendBus(), {{"pretend": True}})
S.find_port = lambda: "pretend arm"
sys.exit(S.main())
""",
    # The real recorder, reading pretend servos and saving into this folder.
    "record.py": """
import argparse, pathlib, sys
sys.path.insert(0, {streamer!r})
import test_record_armed as R
parser = argparse.ArgumentParser()
parser.add_argument("name")
parser.add_argument("--udp-port", type=int)
parser.add_argument("--armed", action="store_true")
args = parser.parse_args()
path = pathlib.Path(__file__).resolve().parent / "recordings" / (args.name + ".txt")
sys.exit(R.recorder(str(path), args.udp_port, args.armed))
""",
    # The real record_sliders.py, saving into this folder.
    "record_sliders.py": """
import pathlib, runpy, sys
sys.path[0] = {streamer!r}
import stream_angles
stream_angles.RECORDINGS = pathlib.Path(__file__).resolve().parent / "recordings"
runpy.run_path({streamer!r} + "/record_sliders.py", run_name="__main__")
""",
    # The real play() of play_on_arm.py, in real time, on simulated servos whose supply dips for a while.
    "play_on_arm.py": """
import argparse, pathlib, sys, time
sys.path.insert(0, {streamer!r})
import play_on_arm as P
import test_play_on_arm as T
from stream_angles import load_session

class Now:
    start = time.perf_counter()
    @property
    def t(self): return time.perf_counter() - self.start
    def sleep(self, seconds): time.sleep(seconds)

class SaggingBus(T.FakeBus):
    def sync_read(self, name, normalize=True, num_retry=0):
        reading = super().sync_read(name, normalize, num_retry)
        if name == "Present_Voltage" and 3 < self.clock.t < 5:
            return dict.fromkeys(reading, 41)
        return reading

parser = argparse.ArgumentParser()
parser.add_argument("session")
parser.add_argument("--udp-port", type=int)
parser.add_argument("--from-anywhere", action="store_true")
args = parser.parse_args()
sys.stdout, sys.stderr = P.Quiet(sys.stdout), P.Quiet(sys.stderr)
P.LIVE = True
samples = load_session(pathlib.Path(__file__).resolve().parent / "recordings" / (args.session + ".txt"))
print("Recording: " + args.session)
sys.exit(P.play(SaggingBus(Now(), T.REST), T.CAL, samples, 1, args.udp_port, args.from_anywhere))
""",
    # The real drive() of drive_arm.py, in real time, on simulated servos.
    "drive_arm.py": """
import argparse, sys, time
sys.path.insert(0, {streamer!r})
import play_on_arm as P
import drive_arm as D
import test_play_on_arm as T

class Now:
    start = time.perf_counter()
    @property
    def t(self): return time.perf_counter() - self.start
    def sleep(self, seconds): time.sleep(seconds)

parser = argparse.ArgumentParser()
parser.add_argument("--udp-port", type=int)
args = parser.parse_args()
sys.stdout, sys.stderr = D.Quiet(sys.stdout), D.Quiet(sys.stderr)
P.LIVE = True
sys.exit(D.drive(T.FakeBus(Now(), T.REST), T.CAL, D.Goals(), args.udp_port))
""",
}


def write_recording(path: pathlib.Path, samples) -> None:
    """Save (time, values) samples the way the recorder does."""
    lines = ["# so101-angles v1", "# made up for simulator/test_menu.py"]
    lines += [A.format_sample(n, t, values) + " 0.000" for n, (t, values) in enumerate(samples)]
    path.write_text("\n".join(lines) + "\n")


def wave(seconds: float = 8.0):
    """A recording that leaves rest, moves every joint and comes back: what the tests play."""
    return T.recording(T.REST, seconds=seconds, come_back=True)


def make_folder(root: pathlib.Path, name: str, recordings: dict) -> pathlib.Path:
    """A scenario's folder: stand-in scripts and its own recordings, oldest first in `recordings`."""
    folder = root / name
    (folder / "streamer" / "recordings").mkdir(parents=True)
    (folder / "states").mkdir()
    for script, body in STAND_INS.items():
        target = folder / "streamer" / script
        target.write_text(f"#!{sys.executable}\n" + body.format(streamer=str(STREAMER)))
        target.chmod(0o755)
    for age, (recording, samples) in enumerate(reversed(list(recordings.items()))):
        path = folder / "streamer" / "recordings" / f"{recording}.txt"
        write_recording(path, samples)
        written = time.time() - 100 * (age + 1)  # a known order in the list: the last one named is the newest
        os.utime(path, (written, written))
    return folder


# ---- Running the simulator and reading what it wrote ----


class Run:
    def __init__(self, folder, done, seconds):
        self.folder, self.out, self.err, self.code, self.seconds = folder, done.stdout, done.stderr, done.returncode, seconds
        self.states = {}
        for file in (folder / "states").glob("*.txt"):
            self.states[file.stem] = dict(line.split("=", 1) for line in file.read_text().splitlines() if "=" in line)

    def __getitem__(self, name):
        return self.states[name]

    def recordings(self) -> list[str]:
        return sorted(p.stem for p in (self.folder / "streamer" / "recordings").glob("*.txt"))


def simulate(folder: pathlib.Path, port: int, steps: list[str], args=(), timeout: float = 120) -> Run:
    """Run the simulator through `steps`. "state NAME" and "shot NAME" are given this folder's paths."""
    script = []
    for step in steps:
        verb, _, rest = step.partition(" ")
        if verb == "state":
            step = f"state {folder / 'states' / (rest + '.txt')}"
        elif verb == "shot":
            step = f"shot {folder / (rest + '.png')}"
        script.append(step)
    command = [str(SIMULATOR), "--port", str(port), "--streamer", str(folder / "streamer"), "--screenshots", str(folder / "shots"),
               "--videos", str(folder / "videos")]
    if script:
        command += ["--do", "; ".join(script)]
    started = time.perf_counter()
    done = subprocess.run(command + [str(a) for a in args], capture_output=True, text=True, timeout=timeout)
    return Run(folder, done, time.perf_counter() - started)


def numbers(state: dict, key: str) -> list[float]:
    return [float(word) for word in state[key].split()]


def number(state: dict, key: str) -> float:
    return float(state[key])


def controls(state: dict) -> list[str]:
    return state["controls"].split("|") if state["controls"] else []


def degrees(radians: float) -> float:
    return math.degrees(radians)


def png_size(path: pathlib.Path) -> tuple[int, int]:
    data = path.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n" and data[12:16] == b"IHDR", f"{path} is not a PNG"
    return struct.unpack(">II", data[16:24])


def png_pixels(path: pathlib.Path) -> tuple[int, int, list[bytes]]:
    """A picture the simulator saved, as its width, its height and its rows of RGB bytes, top row first."""
    data = path.read_bytes()
    width, height = png_size(path)
    packed, at = b"", 8
    while at < len(data):
        (length,), kind = struct.unpack(">I", data[at:at + 4]), data[at + 4:at + 8]
        if kind == b"IDAT":
            packed += data[at + 8:at + 8 + length]
        at += 12 + length
    raw = zlib.decompress(packed)
    row = 1 + 3 * width  # each row begins with a byte saying how it is filtered; the simulator never filters
    assert len(raw) == row * height and all(raw[y * row] == 0 for y in range(height)), f"{path} is not a plain RGB picture"
    return width, height, [raw[y * row + 1:(y + 1) * row] for y in range(height)]


class Checks:
    """The checks one scenario makes: each is a name, whether it held, and what was seen."""

    def __init__(self, scenario: str):
        self.scenario, self.results = scenario, []

    def __call__(self, what: str, ok: bool, seen="") -> bool:
        self.results.append((what, bool(ok), str(seen)))
        return bool(ok)

    def near(self, what: str, got: float, wanted: float, within: float) -> bool:
        return self(what, abs(got - wanted) <= within, f"{got:.4g}, wanted {wanted:.4g} within {within:g}")

    def ran_clean(self, run: Run) -> None:
        self("the simulator finished without a failed step", run.code == 0, f"exit {run.code}: {run.err.strip()[-300:]}")


# ---- The scenarios ----


def idle_views_pictures(c, root, port):
    """The main page with nothing running; the fixed views; saving pictures; folding sections; the frame log."""
    folder = make_folder(root, "idle", {"older": wave(4), "newer": wave(8)})
    log = folder / "frames.csv"
    run = simulate(folder, port, [
        "state idle",
        "key 1", "state front", "key 2", "state side", "key 3", "state top", "key r", "state home",
        "click-on Front (1)", "state front_button", "click-on Top (3)", "state top_button",
        "click-on Side (2)", "state side_button", "click-on Home (R)", "state home_button",
        "key p", "wait 0.4", "state after_p",
        "key P", "wait 0.4", "state after_shift_p",
        "click-on Save a picture of the view (P)", "wait 0.4", "state after_button",
        "click-on Recordings", "state folded", "click-on Recordings", "state unfolded",
        "click-on Source", "click-on Control", "state both_folded", "click-on Source", "click-on Control",
        "shot whole", "wait 0.3", "quit",
    ], ["--frame-log", log])
    c.ran_clean(run)
    idle = run["idle"]
    c("starts on the main page with nothing running", (idle["page"], idle["source"]) == ("Main", "None"), (idle["page"], idle["source"]))
    c("says nothing is arriving", idle["status"] == "Nothing is arriving. Pick a source.", idle["status"])
    c("and that is not a warning", idle["status_is_warning"] == "0", idle["status_is_warning"])
    c("the chip over the view says Idle", idle["following"] == "Idle", idle["following"])
    wanted = "Source|Live arm|Control|Edit servos / move gripper|Move the real arm|Recordings|+ New recording|newer|older|" + VIEWS
    c("the main page has exactly its controls", idle["controls"] == wanted, idle["controls"])
    listed = [entry.split(":") for entry in idle["recordings"].split("|")]
    c("recordings are listed newest first", [name for name, _ in listed] == ["newer", "older"], idle["recordings"])
    c.near("the list knows how long the newer one lasts", float(listed[0][1]), 8 - 1 / 120, 0.02)
    c.near("... and the older one", float(listed[1][1]), 4 - 1 / 120, 0.02)
    c("the real arm is the default for Edit servos, Play and new recordings",
      (idle["edit_real_arm"], idle["with_real_arm"], idle["record_real_arm"]) == ("1", "1", "1"),
      (idle["edit_real_arm"], idle["with_real_arm"], idle["record_real_arm"]))
    c("no ball is shown with nothing running", idle["ik_shown"] == "0", idle["ik_shown"])

    def looks_from(state, azimuth, elevation, heading, what):
        a, e = math.radians(azimuth), math.radians(elevation)
        eye = [LOOKED_AT[0] + math.cos(e) * math.cos(a), LOOKED_AT[1] + math.cos(e) * math.sin(a), LOOKED_AT[2] + math.sin(e)]
        got = numbers(state, "eye")
        c(f"{what}: the camera is a metre from the arm, where that view puts it",
          max(abs(g - w) for g, w in zip(got, eye)) < 1e-6, f"eye {got}, wanted {[round(v, 4) for v in eye]}")
        turned = (number(state, "heading_deg") - heading + 180) % 360 - 180
        c(f"{what}: it faces the arm", abs(turned) < 1e-6 and abs(number(state, "pitch_deg") + elevation) < 1e-6,
          f"heading {state['heading_deg']}, pitch {state['pitch_deg']}")

    looks_from(run["home"], -55, 17, 125, "R")
    looks_from(run["front"], 0, 12, 180, "1")
    looks_from(run["side"], -90, 12, 90, "2")
    looks_from(run["top"], -90, 89, 90, "3")
    for key, button in (("home", "home_button"), ("front", "front_button"), ("side", "side_button"), ("top", "top_button")):
        c(f"the {key} button does what its key does", run[key]["eye"] == run[button]["eye"] and run[key]["pitch_deg"] == run[button]["pitch_deg"],
          run[button]["eye"])
    c("the home view is where the camera started", run["home"]["eye"] == idle["eye"], run["home"]["eye"])

    width, height = (int(v) for v in idle["window"].split())
    whole = png_size(folder / "whole.png")
    scale = whole[0] // width
    c("a picture of the whole window is the window's size", whole == (width * scale, height * scale), whole)
    shots = sorted((folder / "shots").glob("*.png"))
    c("P, Shift-P and the button saved three pictures", len(shots) == 3, [p.name for p in shots])
    sizes = sorted(png_size(p) for p in shots)
    view = ((width - 300) * scale, height * scale)
    c("two are of the 3D view alone and one is of the whole window", sizes == sorted([view, view, whole]), sizes)
    c("each picture is named by date and time", all(p.name.startswith("so101-20") for p in shots), [p.name for p in shots])
    for name in ("after_p", "after_shift_p", "after_button"):
        c(f"{name}: the picture's name shows over the view", run[name]["toast"].startswith("Saved screenshots/so101-"), run[name]["toast"])

    c("folding Recordings hides its contents", "+ New recording" not in controls(run["folded"]) and "newer" not in controls(run["folded"]),
      run["folded"]["controls"])
    c("unfolding brings them back", run["unfolded"]["controls"] == wanted, run["unfolded"]["controls"])
    c("Source and Control fold too", run["both_folded"]["controls"] == "Source|Control|Recordings|+ New recording|newer|older|" + VIEWS,
      run["both_folded"]["controls"])

    rows = [line.split(",") for line in log.read_text().splitlines()]
    c("the frame log has its five columns", rows[0] == ["t_s", "frame_ms", "work_ms", "sample_seq", "sample_age_ms"], rows[0])
    frames = [[float(v) if v else None for v in row] for row in rows[1:]]
    drawn = int(run.out.split("Drew ")[1].split(" frames")[0])
    c("it has a line for every frame but the last", len(frames) == drawn - 1, f"{len(frames)} lines, {drawn} frames")
    c("its times go forwards", all(b[0] > a[0] for a, b in zip(frames, frames[1:])), "")
    c("a frame's start plus its length is the next frame's start",
      all(abs(a[0] + a[1] / 1000 - b[0]) < 2e-4 for a, b in zip(frames, frames[1:])), "")
    c("the program's own work is never longer than the frame", all(0 <= f[2] <= f[1] + 0.01 for f in frames),
      max(f[2] - f[1] for f in frames))
    c("no sample is logged when none arrived", all(f[3] is None and f[4] is None for f in frames), "")
    c("frame times are summed up on exit", "Frame time: median" in run.out and "95th percentile" in run.out, run.out[-300:])


def playback_on_screen(c, root, port):
    """A recording's page; playing on screen; pause, speed, seek, loop, stop; how it ends."""
    folder = make_folder(root, "playback", {"other": wave(4), "wave": wave(20)})
    whole = 20 - 1 / 120  # how long the recording lasts
    log = folder / "frames.csv"
    run = simulate(folder, port, [
        "click-on wave", "state page",
        "click-on Move the real arm", "state unticked",
        "click-on 2x", "click-on Loop", "state settings", "click-on 1x", "click-on Loop",
        "key space", "wait 1.6", "state playing",
        "click-on Move the real arm", "state locked",
        "key space", "wait 0.6", "state paused", "wait 0.6", "state still_paused",
        "seek 0.5", "wait 0.4", "state sought_paused",
        "click-on Resume", "wait 0.6", "state resumed",
        "click-on 2x", "wait 0.4", "state fast_from", "wait 1.0", "state fast_to",
        "click-on 0.25x", "wait 0.4", "state slow_from", "wait 1.0", "state slow_to",
        "click-on 1x", "seek 0.9", "wait 0.4", "state sought",
        "click-on Loop", "wait 2.2", "state looped",
        "click-on Loop", "seek 0.97", "wait 1.6", "state ended",
        "click-on Play", "wait 0.8", "state again", "click-on < Back", "state main_while_playing",
        "click-on Stop", "wait 0.3", "state stopped",
        "wait 0.3", "quit",
    ], ["--frame-log", log])
    c.ran_clean(run)
    page = run["page"]
    c("clicking a recording opens its page", (page["page"], page["chosen"]) == ("Recording", "wave"), (page["page"], page["chosen"]))
    c("with the real arm ticked the page offers Play, Rename and Delete only",
      page["controls"] == "< Back|Recording|Move the real arm|Play|Rename|Delete|" + VIEWS, page["controls"])
    c("its name box holds its name", page["name_typed"] == "wave", page["name_typed"])
    c("unticking the real arm brings out speed and loop",
      run["unticked"]["controls"] == "< Back|Recording|Move the real arm|Play|0.25x|0.5x|1x|2x|Loop|Rename|Delete|" + VIEWS,
      run["unticked"]["controls"])
    c("speed and loop can be set before playing", (run["settings"]["play_speed"], run["settings"]["play_loop"]) == ("2", "1"),
      (run["settings"]["play_speed"], run["settings"]["play_loop"]))

    playing = run["playing"]
    c("Space on the page plays it on screen", (playing["source"], playing["playing"]) == ("Recording", "wave"), playing["source"])
    c("the message box and the chip say so", playing["status"] == "Playing wave on screen only." and playing["following"] == "Playing wave",
      (playing["status"], playing["following"]))
    c("while it plays the page offers Pause and Stop, and not Rename or Delete",
      playing["controls"] == "< Back|Recording|Move the real arm|Pause|Stop|0.25x|0.5x|1x|2x|Loop|" + VIEWS, playing["controls"])
    c.near("the player says how long the recording is", number(playing, "play_total"), whole, 0.02)
    c("about a second and a half in, it is about that far through", 0.9 < number(playing, "play_at") < 1.8, playing["play_at"])
    c("samples arrive at the recorded rate", 100 < number(playing, "samples_per_second") < 135, playing["samples_per_second"])
    c("none are lost", playing["samples_lost"] == "0" and playing["samples_malformed"] == "0", playing["samples_lost"])
    c("the arm on screen has left rest", max(abs(a - b) for a, b in zip(numbers(playing, "last_sample"), REST)) > 0.05, playing["last_sample"])
    c("the real-arm box cannot be changed while something plays", run["locked"]["with_real_arm"] == "0", run["locked"]["with_real_arm"])

    paused, still = run["paused"], run["still_paused"]
    c("Space pauses", paused["play_paused"] == "1" and paused["status"] == "Paused wave on screen only." and paused["following"] == "Paused wave",
      (paused["play_paused"], paused["status"]))
    c("the button becomes Resume", "Resume" in controls(paused) and "Pause" not in controls(paused), paused["controls"])
    c("paused, it stays where it is", paused["play_at"] == still["play_at"], (paused["play_at"], still["play_at"]))
    c("... and no samples arrive", paused["samples_received"] == still["samples_received"], (paused["samples_received"], still["samples_received"]))
    sought = run["sought_paused"]
    c.near("dragging the bar while paused moves to that place", number(sought, "play_at"), 0.5 * whole, 0.15)
    c("... and shows that pose, with one sample", int(sought["samples_received"]) == int(still["samples_received"]) + 1,
      (still["samples_received"], sought["samples_received"]))
    c("Resume carries on from there", run["resumed"]["play_paused"] == "0" and 0.2 < number(run["resumed"], "play_at") - number(sought, "play_at") < 1.0,
      run["resumed"]["play_at"])
    fast = number(run["fast_to"], "play_at") - number(run["fast_from"], "play_at")
    c("at 2x it covers about two seconds a second", 1.6 < fast < 2.5, f"{fast:.2f} s of recording in about 1.0 s")
    slow = number(run["slow_to"], "play_at") - number(run["slow_from"], "play_at")
    c("at 0.25x it covers about a quarter", 0.15 < slow < 0.4, f"{slow:.2f} s of recording in about 1.0 s")
    c.near("dragging the bar while playing jumps there", number(run["sought"], "play_at"), 0.9 * whole + 0.4, 0.35)
    looped = run["looped"]
    c("with Loop on it starts again after the end", looped["source"] == "Recording" and number(looped, "play_at") < 3, looped["play_at"])
    ended = run["ended"]
    c("without Loop it ends by itself", ended["source"] == "None", ended["source"])
    c("... saying so", ended["status"] == "Finished wave. The arm is back at rest." and ended["status_is_warning"] == "0", ended["status"])
    c("... with the arm on screen back where the recording began, at rest",
      max(abs(a - b) for a, b in zip(numbers(ended, "last_sample"), A_rest_of_servos())) < 0.01, ended["last_sample"])
    c("... and the page back to Play, Rename and Delete", "Play" in controls(ended) and "Rename" in controls(ended), ended["controls"])
    c("Play plays it again", run["again"]["source"] == "Recording", run["again"]["source"])
    main = run["main_while_playing"]
    c("Back returns to the list, where the main page offers Stop", main["page"] == "Main" and controls(main)[-7] == "Stop", main["controls"])
    c("Stop stops it", run["stopped"]["source"] == "None", run["stopped"]["source"])

    frames = [line.split(",") for line in log.read_text().splitlines()[1:]]
    drawn_samples = [(int(row[3]), float(row[4])) for row in frames if row[3]]
    c("the frame log names the sample each frame drew", len(drawn_samples) > 300, len(drawn_samples))
    c("... and its age, a few milliseconds", all(0 <= age < 60 for _, age in drawn_samples), max(age for _, age in drawn_samples))
    c("the age of samples is summed up on exit", "Sample age when a frame picked it up" in run.out, run.out[-300:])


def rename_and_delete(c, root, port):
    """The name box: renaming, the editing keys, the names it refuses; deleting with the button and with the keys."""
    folder = make_folder(root, "names", {"gone": wave(4), "beta": wave(4), "alpha": wave(4)})
    run = simulate(folder, port, [
        "click-on alpha", "click-on Rename", "state renaming",
        "type gamma", "key enter", "wait 0.4", "state renamed",
        # A name that is taken, then one that is empty; each is refused, and Cancel puts the old one back.
        "click-on Rename", "type beta", "key enter", "state taken", "click-on Cancel", "state cancelled",
        "click-on Rename", "type <", "key enter", "state empty", "click-on Cancel",
        "click-on Rename", "type zzz", "state typing", "key esc", "state escaped",
        # The editing keys. Typing replaces what is selected; "{" selects leftwards, "[" moves left, "<" is Backspace.
        "click-on Rename", "type abc{{Z", "state selected_typed", "type <", "type bc[Q", "state inserted",
        "type ^a/b!c d-e_f", "state filtered",
        "type ^abcdefghijklmnopqrstuvwxyz0123", "state capped",
        "type ^delta", "click-on Save name", "wait 0.4", "state saved_by_button",
        # Deleting: the key asks, Esc keeps it, Cancel keeps it, Enter deletes.
        "key delete", "state asks", "key esc", "state kept",
        "click-on Delete", "state asks_again", "click-on Cancel", "state kept_again",
        "key delete", "key enter", "wait 0.4", "state deleted",
        # And with the buttons alone.
        "click-on gone", "click-on Delete", "click-on Delete", "wait 0.4", "state deleted_by_button",
        "click-on beta", "click-on < Back", "state back",
        "quit",
    ])
    c.ran_clean(run)
    renaming = run["renaming"]
    c("Rename gives the name box the keyboard", renaming["editing"] == "1", renaming["editing"])
    c("while the name is being changed the page offers Save name and Cancel in place of Rename and Delete",
      renaming["controls"] == "< Back|Recording|Save name|Cancel|Move the real arm|Play|" + VIEWS, renaming["controls"])
    renamed = run["renamed"]
    c("Rename selects the whole name, so typing replaces it, and Enter saves", renamed["chosen"] == "gamma", renamed["chosen"])
    c("... and says so", renamed["status"] == "Renamed alpha to gamma.", renamed["status"])
    c("... and the list has the new name", "gamma:" in renamed["recordings"] and "alpha:" not in renamed["recordings"], renamed["recordings"])
    taken = run["taken"]
    c("a name that is taken is refused, in amber",
      taken["status"] == "There is already a recording called beta. Pick another name." and taken["status_is_warning"] == "1", taken["status"])
    c("... and nothing is renamed", taken["chosen"] == "gamma", taken["chosen"])
    c("Cancel puts the old name back in the box", run["cancelled"]["name_typed"] == "gamma", run["cancelled"]["name_typed"])
    c("an empty name is refused", run["empty"]["status"] == "A recording needs a name." and run["empty"]["status_is_warning"] == "1", run["empty"]["status"])
    c("while a name is typed it is in the box", (run["typing"]["name_typed"], run["typing"]["editing"]) == ("zzz", "1"),
      (run["typing"]["name_typed"], run["typing"]["editing"]))
    c("Esc puts the old name back and leaves the box, and does not quit", (run["escaped"]["name_typed"], run["escaped"]["editing"]) == ("gamma", "0"),
      (run["escaped"]["name_typed"], run["escaped"]["editing"]))
    c("typing over a selection made with Shift and the arrow replaces it", run["selected_typed"]["name_typed"] == "aZ", run["selected_typed"]["name_typed"])
    c("Backspace, then typing in the middle after an arrow key", run["inserted"]["name_typed"] == "abQc", run["inserted"]["name_typed"])
    c("only letters, digits, spaces, - and _ go in", run["filtered"]["name_typed"] == "abc d-e_f", run["filtered"]["name_typed"])
    c("a name stops at 22 characters", run["capped"]["name_typed"] == "abcdefghijklmnopqrstuv", run["capped"]["name_typed"])
    c("Save name saves as Enter does", run["saved_by_button"]["chosen"] == "delta" and run["saved_by_button"]["status"] == "Renamed gamma to delta.",
      run["saved_by_button"]["status"])

    asks = run["asks"]
    c("the Delete key asks first, in amber",
      asks["page"] == "ConfirmDelete" and asks["status"] == "Delete the recording delta? This cannot be undone." and asks["status_is_warning"] == "1",
      (asks["page"], asks["status"]))
    c("the question offers Delete and Cancel", asks["controls"] == "Delete|Cancel|" + VIEWS, asks["controls"])
    c("Esc keeps the recording, and does not quit", run["kept"]["page"] == "Recording", run["kept"]["page"])
    c("the Delete button asks too", run["asks_again"]["page"] == "ConfirmDelete", run["asks_again"]["page"])
    c("Cancel keeps the recording", run["kept_again"]["page"] == "Recording" and "delta:" in run["kept_again"]["recordings"], run["kept_again"]["recordings"])
    deleted = run["deleted"]
    c("Enter deletes it and goes back to the list", (deleted["page"], deleted["status"]) == ("Main", "Deleted delta."), (deleted["page"], deleted["status"]))
    c("... and it is gone from the list", "delta:" not in deleted["recordings"], deleted["recordings"])
    by_button = run["deleted_by_button"]
    c("the two Delete buttons delete as well", by_button["status"] == "Deleted gone." and by_button["recordings"].split(":")[0] == "beta", by_button["recordings"])
    c("Back returns to the list", run["back"]["page"] == "Main", run["back"]["page"])
    c("on disk: one renamed twice and deleted, one deleted, one untouched", run.recordings() == ["beta"], run.recordings())


def long_list(c, root, port):
    """More recordings than fit: the list shows eight and scrolls."""
    names = [f"r{n:02d}" for n in range(1, 12)]
    folder = make_folder(root, "list", {name: wave(4) for name in names})
    run = simulate(folder, port, [
        "state top", "scroll -3", "state down_three", "scroll -10", "state bottom", "scroll 1", "state up_one", "scroll 50", "state top_again",
        "scroll -3", "click-on r01", "state opened", "quit",
    ])
    c.ran_clean(run)

    def shown(state):
        return [label for label in controls(state) if label.startswith("r") and label[1:].isdigit()]

    c("all eleven are known", run["top"]["recordings"].count("|") == 10, run["top"]["recordings"])
    c("eight show, the newest first", shown(run["top"]) == names[:2:-1], shown(run["top"]))
    c("scrolling down three shows the three oldest", shown(run["down_three"]) == names[7::-1] and run["down_three"]["first_shown"] == "3",
      shown(run["down_three"]))
    c("it does not scroll past the end", run["bottom"]["first_shown"] == "3", run["bottom"]["first_shown"])
    c("scrolling up one comes back by one", run["up_one"]["first_shown"] == "2", run["up_one"]["first_shown"])
    c("it does not scroll past the top", run["top_again"]["first_shown"] == "0", run["top_again"]["first_shown"])
    c("a recording scrolled into view can be opened", run["opened"]["chosen"] == "r01", run["opened"]["chosen"])


def record_by_hand(c, root, port):
    """A new recording from the (pretend) real arm: its name, the countdown, REC, stopping, cancelling."""
    folder = make_folder(root, "by_hand", {"wave": wave(4)})
    recordings = folder / "streamer" / "recordings"
    run = simulate(folder, port, [
        "click-on + New recording", "state page",
        "focus 1", "type my take", "state named",
        "click-on Start", "wait 0.6", "state counting", "wait 1.2", "state counting_on", "wait 1.9", "state live",
        "wait 1.5", "state live_on", "key space", "wait 0.9", "state saved",
        # A name that is taken, and no name at all.
        "click-on + New recording", "focus 1", "type my take", "click-on Start", "state taken",
        "focus 1", "type <", "key enter", "state empty", "click-on < Back", "state back",
        # Called off with Cancel, then with Esc. Enter in the name box starts it too.
        "click-on + New recording", "state second_name", "click-on Start", "wait 0.8", "click-on Cancel", "wait 0.8", "state cancelled",
        "click-on + New recording", "focus 1", "type by enter", "key enter", "wait 0.8", "state counting_again",
        "key esc", "wait 0.8", "state escaped",
        # Stopped with the button.
        "click-on + New recording", "click-on Start", "wait 4.5", "click-on Stop and save (Space)", "wait 0.9", "state saved_by_button",
        "quit",
    ])
    c.ran_clean(run)
    page = run["page"]
    c("+ New recording opens its page with a free name", (page["page"], page["name_typed"]) == ("NewRecording", "take-01"), (page["page"], page["name_typed"]))
    c("the page has Back, Use the real arm and Start", page["controls"] == "< Back|New recording|Use the real arm|Start|" + VIEWS, page["controls"])
    c("giving the name box the keyboard selects the name, so typing replaces it", run["named"]["name_typed"] == "my take", run["named"]["name_typed"])
    counting = run["counting"]
    c("Start begins a count from three", 2.0 < number(counting, "countdown_left") < 2.7, counting["countdown_left"])
    c("the message box counts with it",
      counting["status"] == "Recording my take starts in 3. Get your hands on the arm; nothing is saved until the count reaches zero.", counting["status"])
    c("the chip says it is getting ready", counting["following"] == "Getting ready: my take", counting["following"])
    c("the only thing to press is Cancel", counting["controls"] == "Cancel|" + VIEWS, counting["controls"])
    c("it does not count as recording yet", counting["rec_live"] == "0", counting["rec_live"])
    on = run["counting_on"]
    c("during the count the screen already follows the arm", int(on["samples_received"]) > 60 and number(on, "samples_per_second") > 80,
      (on["samples_received"], on["samples_per_second"]))
    live = run["live"]
    c("at zero it is recording", live["rec_live"] == "1" and live["countdown_left"] == "0", (live["rec_live"], live["countdown_left"]))
    c("the chip and the message box say so", live["following"] == "Recording my take" and live["status"].startswith("Recording my take, 0:0"),
      (live["following"], live["status"]))
    c("the only thing to press is Stop and save", live["controls"] == "Stop and save (Space)|" + VIEWS, live["controls"])
    c("the clock runs", 1.2 < number(run["live_on"], "rec_seconds") - number(live, "rec_seconds") < 2.2, run["live_on"]["rec_seconds"])
    saved = run["saved"]
    c("Space stops it", saved["source"] == "None", saved["source"])
    c("the message box says it stopped and what was saved", saved["status"].startswith("Recording stopped. Saved my take, 0:0") and saved["status"].endswith(" long."),
      saved["status"])
    c("... and so does the view, for a moment", saved["toast"].startswith("Stopped: saved my take (0:0"), saved["toast"])
    c("the new recording heads the list", saved["recordings"].startswith("my take:"), saved["recordings"])
    length = float(saved["recordings"].split("|")[0].split(":")[1])
    c("it is as long as the time from zero to Space", 2.6 < length < 4.2, f"{length:.2f} s")
    samples = A_samples(recordings / "my take.txt")
    c("the file's samples are numbered from 0", [seq for seq, _ in samples] == list(range(len(samples))), len(samples))
    c("... at the recorder's hundred a second", abs(len(samples) / max(length, 0.1) - 100) < 8, f"{len(samples)} samples in {length:.2f} s")
    c("nothing from the three seconds of the count is in it", length < number(saved, "time") - number(counting, "time") - 2.0,
      f"{length:.2f} s long; {number(saved, 'time') - number(counting, 'time'):.2f} s from the start of the count to after the stop")

    taken = run["taken"]
    c("a name that is taken is refused, in amber, and the page stays",
      (taken["page"], taken["status"], taken["status_is_warning"]) == ("NewRecording", "There is already a recording called my take. Pick another name.", "1"),
      (taken["page"], taken["status"]))
    c("no name is refused too", run["empty"]["status"] == "Give the recording a name first." and run["empty"]["page"] == "NewRecording", run["empty"]["status"])
    c("Back leaves the page", run["back"]["page"] == "Main" and run["back"]["source"] == "None", run["back"]["page"])
    c("the next free name is offered", run["second_name"]["name_typed"] == "take-01", run["second_name"]["name_typed"])
    cancelled = run["cancelled"]
    c("Cancel during the count stops it", (cancelled["source"], cancelled["countdown_left"]) == ("None", "0"), (cancelled["source"], cancelled["countdown_left"]))
    c("... saying nothing was recorded", cancelled["status"] == "Cancelled. Nothing was recorded." and cancelled["status_is_warning"] == "0", cancelled["status"])
    c("Enter in the name box starts the count", number(run["counting_again"], "countdown_left") > 1.5 and run["counting_again"]["source"] == "Record",
      run["counting_again"]["countdown_left"])
    escaped = run["escaped"]
    c("Esc during the count calls it off, and does not quit", (escaped["source"], escaped["status"]) == ("None", "Cancelled. Nothing was recorded."),
      (escaped["source"], escaped["status"]))
    by_button = run["saved_by_button"]
    c("the Stop and save button stops it as Space does", by_button["status"].startswith("Recording stopped. Saved take-01, 0:0"), by_button["status"])
    c("on disk: the two that were stopped, and neither that was called off", run.recordings() == ["my take", "take-01", "wave"], run.recordings())


def A_samples(path: pathlib.Path) -> list[tuple[int, float]]:
    """(seq, time) of the samples in a recording, or none if it is not there."""
    if not path.exists():
        return []
    rows = [line.split() for line in path.read_text().splitlines() if line and not line.startswith("#")]
    return [(int(row[0]), float(row[1])) for row in rows]


def record_with_sliders(c, root, port):
    """A new recording from the sliders and the ball, with no arm: the count, REC, the table, back to rest, the file."""
    folder = make_folder(root, "by_sliders", {"wave": wave(4)})
    run = simulate(folder, port, [
        "click-on + New recording", "click-on Use the real arm", "state switched",
        "click-on Start", "wait 0.6", "state counting", "wait 3.3", "state live",
        "slide Elbow 0.3", "wait 2.5", "state elbow_moving", "wait 2.0", "state elbow_there",
        "slide Gripper 1", "slide Wrist roll 0.3", "wait 5.5", "state two_more",
        "dragball -40 -110", "wait 0.8", "state dragging", "wait 2.7", "state dragged",
        "dragball 80 600", "wait 5.0", "state pushed_down",
        "key space", "wait 0.4", "state finishing", "wait 9", "state saved",
        "quit",
    ])
    c.ran_clean(run)
    c("the switch chooses the sliders", run["switched"]["record_real_arm"] == "0", run["switched"]["record_real_arm"])
    counting = run["counting"]
    c("the count runs with nothing started yet", counting["source"] == "None" and 2.0 < number(counting, "countdown_left") < 2.7,
      (counting["source"], counting["countdown_left"]))
    c("the message box says the sliders come at zero",
      counting["status"] == "Recording take-01 starts in 3. The sliders appear when the count reaches zero.", counting["status"])
    live = run["live"]
    c("at zero the sliders and the ball appear and it is recording", (live["source"], live["rec_live"], live["have_ranges"], live["ik_shown"]) == ("Compose", "1", "1", "1"),
      (live["source"], live["rec_live"], live["have_ranges"], live["ik_shown"]))
    c("the page has the six sliders, the ball's section and Stop and save",
      live["controls"] == "Servos|Shoulder pan|Shoulder lift|Elbow|Wrist flex|Wrist roll|Gripper|Gripper target|Stop and save (Space)|" + VIEWS, live["controls"])
    c("the pretend arm starts at rest", max(abs(a - b) for a, b in zip(numbers(live, "led_pose"), REST)) < 1e-4, live["led_pose"])
    c("the ball sits at the gripper", number(live, "ik_miss") == 0, live["ik_miss"])
    low, high = numbers(live, "slider_low"), numbers(live, "slider_high")
    wanted = low[ELBOW] + 0.3 * (high[ELBOW] - low[ELBOW])
    moving, there = run["elbow_moving"], run["elbow_there"]
    c.near("a slider sets the pose asked for", numbers(moving, "slider_goal")[ELBOW], wanted, 1e-6)
    gone = degrees(abs(numbers(moving, "led_pose")[ELBOW] - REST[ELBOW]))
    c("the pretend arm heads there at no more than 40 degrees a second", 60 < gone < 2.6 * 40 + 1, f"{gone:.0f} degrees in about 2.5 s")
    c.near("... and arrives", numbers(there, "led_pose")[ELBOW], wanted, 1e-6)
    c("the arm on screen is where the pretend arm is", max(abs(a - b) for a, b in zip(numbers(there, "last_sample"), numbers(there, "led_pose"))) < 0.02,
      there["last_sample"])
    c("only the elbow moved", all(numbers(there, "led_pose")[k] == numbers(live, "led_pose")[k] for k in (PAN, LIFT, WRIST, ROLL, GRIPPER)), there["led_pose"])
    more = numbers(run["two_more"], "led_pose")
    c.near("two sliders moved together both arrive: the gripper", more[GRIPPER], high[GRIPPER], 1e-6)
    c.near("... and the wrist roll", more[ROLL], low[ROLL] + 0.3 * (high[ROLL] - low[ROLL]), 1e-6)
    dragging, dragged = run["dragging"], run["dragged"]
    c("the ball can be picked up and dragged", dragging["ik_grabbed"] == "1", dragging["ik_grabbed"])
    c("letting go lets go", dragged["ik_grabbed"] == "0", dragged["ik_grabbed"])
    turned = [degrees(abs(a - b)) for a, b in zip(numbers(dragged, "slider_goal"), numbers(run["two_more"], "slider_goal"))]
    c("dragging the ball changes the sliders of the joints the solver turns", sum(1 for k in (PAN, LIFT, ELBOW, WRIST) if turned[k] > 1) >= 2, [round(v) for v in turned])
    c("... and leaves the wrist roll and the gripper alone", turned[ROLL] < 1e-6 and turned[GRIPPER] < 1e-6, turned[4:])
    c("the pretend arm ends up at the pose the solver found", max(abs(a - b) for a, b in zip(numbers(dragged, "led_pose"), numbers(dragged, "slider_goal"))) < 1e-6,
      dragged["led_pose"])
    for name in ("live", "elbow_moving", "elbow_there", "two_more", "dragging", "dragged", "pushed_down"):
        c(f"{name}: the arm on screen is not in the table", number(run[name], "arm_depth") <= 2e-4, f"{number(run[name], 'arm_depth') * 1000:.2f} mm")
        c(f"{name}: ... nor in itself", number(run[name], "self_depth") <= 0, f"{number(run[name], 'self_depth') * 1000:.2f} mm")
    finishing = run["finishing"]
    c("Space begins the stop: it is finishing", (finishing["finishing"], finishing["source"]) == ("1", "Compose"), (finishing["finishing"], finishing["source"]))
    c("... the message box says the arm goes back to rest first", finishing["status"] == "Finishing take-01: the arm on screen goes back to rest, then it is saved.",
      finishing["status"])
    c("... and there is nothing to press", finishing["controls"] == VIEWS, finishing["controls"])
    saved = run["saved"]
    c("then it is saved and says so", saved["source"] == "None" and saved["status"].startswith("Recording stopped. Saved take-01, 0:"), saved["status"])
    c("the arm on screen is back at rest", max(abs(a - b) for a, b in zip(numbers(saved, "last_sample"), REST)) < 1e-3, saved["last_sample"])

    path = folder / "streamer" / "recordings" / "take-01.txt"
    poses = [values for _, values in A.load_session(path)]
    c("the file starts at rest", max(abs(a - b) for a, b in zip(poses[0], REST)) < 1e-4, poses[0])
    c("the file ends at rest", max(abs(a - b) for a, b in zip(poses[-1], REST)) < 1e-4, poses[-1])
    c("play_on_arm.py would accept where it starts", P.at_rest(P.to_ticks(poses[0], T.CAL), T.CAL), "")
    step = max(degrees(abs(b[k] - a[k])) for a, b in zip(poses, poses[1:]) for k in range(5))
    c("no joint steps further between samples than 50 degrees a second allows", step <= 50 / 120 + 0.01, f"{step:.3f} degrees")
    furthest = max(degrees(abs(pose[k] - REST[k])) for pose in poses for k in range(5))
    c("it holds real motion", furthest > 60, f"{furthest:.0f} degrees from rest at most")
    checked = subprocess.run([str(SIMULATOR), "--check-table", str(path)], capture_output=True, text=True)
    c("the whole file keeps the arm out of the table", checked.returncode == 0 and "stays clear of the table" in checked.stdout, checked.stdout.strip().split(": ")[-1])
    checked = subprocess.run([str(SIMULATOR), "--check-self", str(path)], capture_output=True, text=True)
    c("... and out of itself", checked.returncode == 0 and "stays clear of itself" in checked.stdout, checked.stdout.strip().split(": ")[-1])


def pose_on_screen(c, root, port):
    """Edit servos / move gripper with the real arm unticked: the sliders, the ball, the table, the arm itself, Done."""
    folder = make_folder(root, "pose", {"wave": wave(4)})
    run = simulate(folder, port, [
        "click-on Move the real arm", "state unticked", "click-on Edit servos / move gripper", "wait 1.5", "state on",
        # From rest, lifting the shoulder alone would swing the folded gripper into the table: refused.
        "slide Shoulder lift 0.9", "wait 0.25", "state refused_at_once", "wait 0.7", "state refused",
        # Open the elbow first and it is free to lift.
        "slide Elbow 0.25", "wait 5.0", "state opened", "slide Shoulder lift 0.45", "wait 3.5", "state lifted",
        # Folding the elbow right back from there would put the gripper through the arm's own base: stopped on the way.
        "slide Elbow 1", "wait 3.6", "state folded_at_once", "wait 1.5", "state folded", "slide Elbow 0.25", "wait 4.0", "state reopened",
        "slide Shoulder pan 0.2", "slide Wrist flex 0.6", "wait 3.5", "state panned",
        # The ball: a small drag it can follow, one into the table, one far out of reach.
        "dragball 50 -40", "wait 3.0", "state followed",
        "dragball 0 700", "wait 0.9", "state down_dragging", "wait 4.5", "state down",
        "dragball -900 -900", "wait 1.0", "state far_dragging", "wait 3.5", "state far_let_go",
        "click-on Done", "wait 0.3", "state finishing", "wait 9", "state done",
        "quit",
    ])
    c.ran_clean(run)
    c("the box under the button can be unticked", run["unticked"]["edit_real_arm"] == "0", run["unticked"]["edit_real_arm"])
    on = run["on"]
    c("unticked, the button starts at once, with no question", (on["source"], on["page"], on["motors_on"]) == ("Pose", "Main", "0"), (on["source"], on["page"]))
    c("the message box says the real arm is not touched",
      on["status"] == "Edit servos, on screen only. Move the sliders or drag the orange ball; the real arm is not touched.", on["status"])
    c("the page has the six sliders, the ball's section and Done",
      on["controls"] == "Servos|Shoulder pan|Shoulder lift|Elbow|Wrist flex|Wrist roll|Gripper|Gripper target|Done|" + VIEWS, on["controls"])
    c("the pretend arm is at rest and the ball at its gripper", max(abs(a - b) for a, b in zip(numbers(on, "led_pose"), REST)) < 1e-4 and on["ik_shown"] == "1", on["led_pose"])
    c("the arm at rest is just clear of the table", -0.01 < number(on, "arm_depth") <= 0, f"{number(on, 'arm_depth') * 1000:.2f} mm")
    c("... and counts as clear of itself, whatever the model shows there", -0.01 < number(on, "self_depth") <= -0.0015, f"{number(on, 'self_depth') * 1000:.2f} mm")

    refused = run["refused"]
    c("the table says no, over the view", run["refused_at_once"]["toast"] == "The table is in the way", run["refused_at_once"]["toast"])
    c("the shoulder barely moves", degrees(abs(numbers(refused, "led_pose")[LIFT] - REST[LIFT])) < 3, degrees(numbers(refused, "led_pose")[LIFT] - REST[LIFT]))
    c("its slider goes back to where the joint is", abs(numbers(refused, "slider_goal")[LIFT] - numbers(refused, "led_pose")[LIFT]) < 1e-9,
      (refused["slider_goal"], refused["led_pose"]))
    low, high = numbers(on, "slider_low"), numbers(on, "slider_high")
    c.near("with the elbow opened first", numbers(run["opened"], "led_pose")[ELBOW], low[ELBOW] + 0.25 * (high[ELBOW] - low[ELBOW]), 1e-6)
    c.near("... the shoulder is free to lift", numbers(run["lifted"], "led_pose")[LIFT], low[LIFT] + 0.45 * (high[LIFT] - low[LIFT]), 1e-6)
    folded = run["folded"]
    c("the arm says no to going into itself, over the view", run["folded_at_once"]["toast"] == "The arm is in its own way", run["folded_at_once"]["toast"])
    c("the elbow stops part of the way, short of where its slider was put",
      math.radians(40) < numbers(folded, "led_pose")[ELBOW] < high[ELBOW] - math.radians(10), degrees(numbers(folded, "led_pose")[ELBOW]))
    c("... with the gripper up against the base and not in it", -0.004 < number(folded, "self_depth") <= -0.001, f"{number(folded, 'self_depth') * 1000:.2f} mm")
    c("its slider goes back to where the joint is", abs(numbers(folded, "slider_goal")[ELBOW] - numbers(folded, "led_pose")[ELBOW]) < 1e-9,
      (folded["slider_goal"], folded["led_pose"]))
    c("only the elbow moved", all(numbers(folded, "led_pose")[k] == numbers(run["lifted"], "led_pose")[k] for k in (PAN, LIFT, WRIST, ROLL, GRIPPER)), folded["led_pose"])
    c.near("... and it opens again freely", numbers(run["reopened"], "led_pose")[ELBOW], low[ELBOW] + 0.25 * (high[ELBOW] - low[ELBOW]), 1e-6)
    panned = numbers(run["panned"], "led_pose")
    c.near("the shoulder pan follows its slider", panned[PAN], low[PAN] + 0.2 * (high[PAN] - low[PAN]), 1e-6)
    c.near("... and the wrist its own", panned[WRIST], low[WRIST] + 0.6 * (high[WRIST] - low[WRIST]), 1e-6)

    followed = run["followed"]
    c("the gripper follows a ball dragged a little way", number(followed, "ik_miss") == 0 and followed["slider_goal"] != run["panned"]["slider_goal"], followed["slider_goal"])
    c("... the pretend arm arriving at the solver's pose", max(abs(a - b) for a, b in zip(numbers(followed, "led_pose"), numbers(followed, "slider_goal"))) < 1e-6, "")
    down = run["down"]
    c("dragged far below the table, the ball stops on it", numbers(run["down_dragging"], "ik_target")[2] < 0.03, run["down_dragging"]["ik_target"])
    c("... and the arm stops at the table instead of going through", number(down, "arm_depth") <= 2e-4, f"{number(down, 'arm_depth') * 1000:.2f} mm")
    far = run["far_dragging"]
    c("dragged far out of reach, the ball is held and the gripper is short of it", far["ik_grabbed"] == "1" and number(far, "ik_miss") > 0.05,
      f"{number(far, 'ik_miss') * 100:.1f} cm short")
    let_go = run["far_let_go"]
    c("let go there, the ball goes back to the gripper", (let_go["ik_grabbed"], number(let_go, "ik_miss")) == ("0", 0.0), (let_go["ik_grabbed"], let_go["ik_miss"]))
    c("every joint stayed inside its slider's range throughout",
      all(l - 1e-9 <= v <= h + 1e-9 for name in run.states for v, l, h in zip(numbers(run[name], "led_pose"), low, high) if run[name]["have_ranges"] == "1"), "")
    for name in ("refused", "opened", "lifted", "folded_at_once", "folded", "reopened", "panned", "followed", "down_dragging", "down", "far_dragging", "far_let_go"):
        c(f"{name}: the arm on screen is not in the table", number(run[name], "arm_depth") <= 2e-4, f"{number(run[name], 'arm_depth') * 1000:.2f} mm")
        c(f"{name}: ... nor in itself", number(run[name], "self_depth") <= 0, f"{number(run[name], 'self_depth') * 1000:.2f} mm")
    finishing = run["finishing"]
    c("Done sends it back to rest", (finishing["finishing"], finishing["status"], finishing["controls"]) == ("1", "Going back to rest...", VIEWS),
      (finishing["finishing"], finishing["status"]))
    done = run["done"]
    c("... and then it is over, with the arm on screen at rest", done["source"] == "None" and max(abs(a - b) for a, b in zip(numbers(done, "last_sample"), REST)) < 1e-3,
      (done["source"], done["last_sample"]))
    c("nothing was recorded", run.recordings() == ["wave"], run.recordings())


def drive_the_arm(c, root, port):
    """Edit servos / move gripper with the real arm ticked, on simulated servos: the question, the sliders, the ball, Done."""
    folder = make_folder(root, "drive", {"wave": wave(4)})
    run = simulate(folder, port, [
        "click-on Edit servos / move gripper", "state asks", "key esc", "state escaped",
        "click-on Edit servos / move gripper", "key enter", "key space", "state keys_do_not_answer", "click-on Cancel", "state cancelled",
        "click-on Edit servos / move gripper", "click-on Switch the motors on", "wait 2.0", "state on",
        "slide Elbow 0.3", "wait 1.0", "state moving", "wait 3.5", "state there",
        "dragball -40 -110", "wait 4.5", "state dragged",
        "click-on Done", "wait 0.3", "state asked", "wait 12", "state done",
        "quit",
    ], timeout=150)
    c.ran_clean(run)
    asks = run["asks"]
    c("ticked, the button asks first", (asks["page"], asks["source"]) == ("ConfirmEdit", "None"), (asks["page"], asks["source"]))
    c("... with a warning in amber that the motors come on", asks["status"].startswith("This switches the real arm's motors on") and asks["status_is_warning"] == "1",
      asks["status"])
    c("... and two answers", asks["controls"] == "Switch the motors on|Cancel|" + VIEWS, asks["controls"])
    c("Esc says no, and does not quit", (run["escaped"]["page"], run["escaped"]["source"]) == ("Main", "None"), run["escaped"]["page"])
    c("Enter and Space do not say yes: only the click does", (run["keys_do_not_answer"]["page"], run["keys_do_not_answer"]["source"]) == ("ConfirmEdit", "None"),
      (run["keys_do_not_answer"]["page"], run["keys_do_not_answer"]["source"]))
    c("Cancel says no", (run["cancelled"]["page"], run["cancelled"]["source"]) == ("Main", "None"), run["cancelled"]["page"])
    on = run["on"]
    c("the click switches the motors on", (on["source"], on["motors_on"]) == ("Edit", "1"), (on["source"], on["motors_on"]))
    c("the script's words are shown", on["status"] == "Motors on. The arm follows the sliders." and on["following"] == "Edit servos", on["status"])
    c("the supply voltage is shown, now and at its lowest", number(on, "supply_now") == 4.6 and number(on, "supply_lowest") == 4.6, (on["supply_now"], on["supply_lowest"]))
    c("the page has the sliders, the ball's section and Done",
      on["controls"] == "Servos|Shoulder pan|Shoulder lift|Elbow|Wrist flex|Wrist roll|Gripper|Gripper target|Done|" + VIEWS, on["controls"])
    c("the ball is at the gripper", on["ik_shown"] == "1" and number(on, "ik_miss") == 0, on["ik_shown"])
    c("what is said is also printed for the terminal", "[arm] Motors on. The arm follows the sliders." in run.out, "")
    c("... but not the twice-a-second voltage", "[arm] SUPPLY" not in run.out, "")
    low, high = numbers(on, "slider_low"), numbers(on, "slider_high")
    wanted = low[ELBOW] + 0.3 * (high[ELBOW] - low[ELBOW])
    moving, there = run["moving"], run["there"]
    gone = degrees(abs(numbers(moving, "last_sample")[ELBOW] - numbers(on, "last_sample")[ELBOW]))
    c("a slider drives the arm's joint at no more than 40 degrees a second", 15 < gone < 1.3 * 40 + 6, f"{gone:.0f} degrees in about 1.0 s")
    c.near("... to where the slider says", numbers(there, "last_sample")[ELBOW], wanted, math.radians(1.5))
    dragged = run["dragged"]
    turned = [degrees(abs(a - b)) for a, b in zip(numbers(dragged, "slider_goal"), numbers(there, "slider_goal"))]
    c("dragging the ball changes the sliders", sum(1 for k in (PAN, LIFT, ELBOW, WRIST) if turned[k] > 1) >= 2, [round(v) for v in turned])
    c("... and the arm goes to the pose they show", max(abs(a - b) for a, b in zip(numbers(dragged, "last_sample")[:4], numbers(dragged, "slider_goal")[:4])) < math.radians(2),
      (dragged["last_sample"], dragged["slider_goal"]))
    c("... so the gripper ends on the ball", number(dragged, "ik_miss") == 0, dragged["ik_miss"])
    asked = run["asked"]
    c("Done asks the script to take the arm back to rest", (asked["asked_to_finish"], asked["status"], asked["controls"]) == ("1", "Going back to rest...", VIEWS),
      (asked["asked_to_finish"], asked["status"], asked["controls"]))
    c("the ball is put away while it does", asked["ik_shown"] == "0", asked["ik_shown"])
    done = run["done"]
    c("it ends with the arm at rest and the motors off, said plainly",
      done["source"] == "None" and done["status"].startswith("The arm is back at rest and its motors are off. Supply voltage: 4.9 V before starting, 4.6 V at its lowest"),
      done["status"])
    c("... and not as a warning", done["status_is_warning"] == "0", done["status_is_warning"])
    c("the arm on screen is where rest is", max(abs(a - b) for a, b in zip(numbers(done, "last_sample"), A_rest_of_servos())) < math.radians(1), done["last_sample"])
    c("the script finished cleanly", "[arm] Back at rest." in run.out and "[arm] finished with exit code 0" in run.out, run.out[-400:])


def A_rest_of_servos() -> list[float]:
    """Where the simulated servos rest, in a sample's units (a few ticks from the pretend arm's rest)."""
    return P.to_angles(T.REST, T.CAL)


def close_while_driving(c, root, port):
    """Closing the window while the motors are on: the arm is folded away first, then the simulator quits."""
    folder = make_folder(root, "close", {"wave": wave(4)})
    run = simulate(folder, port, [
        "click-on Edit servos / move gripper", "click-on Switch the motors on", "wait 2.0",
        "slide Elbow 0.5", "wait 2.0", "state away", "close", "wait 0.5", "state closing",
    ], timeout=60)  # no quit step: it has to quit by itself
    c.ran_clean(run)
    c("the arm had been moved away from rest", degrees(abs(numbers(run["away"], "last_sample")[ELBOW] - A_rest_of_servos()[ELBOW])) > 40, run["away"]["last_sample"])
    closing = run["closing"]
    c("the window stays open while the arm goes back", closing["source"] == "Edit" and closing["asked_to_finish"] == "1", (closing["source"], closing["asked_to_finish"]))
    c("... saying what it is doing", closing["status"] == "Going back to rest, then quitting. Close the window again to quit now.", closing["status"])
    c("the arm got back to rest before the simulator quit", "[arm] Back at rest." in run.out and "[arm] finished with exit code 0" in run.out, run.out[-400:])
    c("then it quit by itself", run.code == 0 and run.seconds < 40, f"exit {run.code} after {run.seconds:.0f} s")


def play_on_the_arm(c, root, port):
    """A recording played on the (simulated) real arm, stopped early with Space."""
    folder = make_folder(root, "arm_stop", {"wave": wave(8)})
    run = simulate(folder, port, [
        "click-on wave", "key space", "state asks", "key space", "key enter", "state still_asks", "click-on Cancel", "state cancelled",
        "click-on Play", "key esc", "state escaped",
        "click-on Play", "click-on Switch the motors on and play", "wait 2.5", "state playing", "wait 3.3", "state after_dip",
        "key space", "wait 0.4", "state stopping", "wait 12", "state stopped",
        "quit",
    ], timeout=150)
    c.ran_clean(run)
    asks = run["asks"]
    c("Space on the page, with the real arm ticked, asks first", (asks["page"], asks["source"]) == ("ConfirmArmPlayback", "None"), (asks["page"], asks["source"]))
    c("... with the warning in amber", asks["status"].startswith("This switches the real arm's motors on") and asks["status_is_warning"] == "1", asks["status"])
    c("... and two answers", asks["controls"] == "Switch the motors on and play|Cancel|" + VIEWS, asks["controls"])
    c("Space and Enter do not say yes", (run["still_asks"]["page"], run["still_asks"]["source"]) == ("ConfirmArmPlayback", "None"), run["still_asks"]["page"])
    c("Cancel goes back to the recording's page", (run["cancelled"]["page"], run["cancelled"]["source"]) == ("Recording", "None"), run["cancelled"]["page"])
    c("Esc does too", (run["escaped"]["page"], run["escaped"]["source"]) == ("Recording", "None"), run["escaped"]["page"])
    playing = run["playing"]
    c("the click plays it on the arm", (playing["source"], playing["motors_on"], playing["following"]) == ("ArmPlayback", "1", "Playing wave on the arm"),
      (playing["source"], playing["following"]))
    c("the only thing to press is Stop", playing["controls"] == "Stop: back to rest|" + VIEWS, playing["controls"])
    c.near("the script says how long the recording is", number(playing, "play_total"), 7.99, 0.02)
    c("... and how far through it is", 0.8 < number(playing, "play_at") < 2.6, playing["play_at"])
    c("the supply voltage is shown", number(playing, "supply_now") == 4.6, playing["supply_now"])
    c("the screen shows the arm moving", max(abs(a - b) for a, b in zip(numbers(playing, "last_sample"), A_rest_of_servos())) > 0.05, playing["last_sample"])
    c("no ball is shown while a recording plays", playing["ik_shown"] == "0", playing["ik_shown"])
    dip = run["after_dip"]
    c("a dip in the supply is caught as the lowest reading", number(dip, "supply_lowest") == 4.1, dip["supply_lowest"])
    c("... and the reading recovers", number(dip, "supply_now") == 4.6, dip["supply_now"])
    stopping = run["stopping"]
    c("Space sends the arm back to rest", (stopping["asked_to_finish"], stopping["controls"]) == ("1", VIEWS), (stopping["asked_to_finish"], stopping["controls"]))
    stopped = run["stopped"]
    c("it ends saying it stopped early, with the arm at rest and the motors off",
      stopped["source"] == "None" and stopped["status"].startswith("Stopped early. The arm is back at rest and its motors are off. Supply voltage: 4.9 V before starting, 4.1 V"),
      stopped["status"])
    c("... which is not a warning", stopped["status_is_warning"] == "0", stopped["status_is_warning"])
    c("the arm on screen is at rest", max(abs(a - b) for a, b in zip(numbers(stopped, "last_sample"), A_rest_of_servos())) < math.radians(1), stopped["last_sample"])
    c("the script went back to rest", "[arm] Stopping early." in run.out and "[arm] Back at rest." in run.out, run.out[-500:])


def play_on_the_arm_to_the_end(c, root, port):
    """A recording played on the (simulated) real arm all the way through, and stopped with the button on a second go."""
    folder = make_folder(root, "arm_whole", {"wave": wave(5)})
    run = simulate(folder, port, [
        "click-on wave", "click-on Play", "click-on Switch the motors on and play", "wait 3.0", "state playing", "wait 8", "state played",
        "click-on Play", "click-on Switch the motors on and play", "wait 2.5", "click-on Stop: back to rest", "wait 10", "state stopped",
        "quit",
    ], timeout=150)
    c.ran_clean(run)
    c.near("it plays", number(run["playing"], "play_total"), 4.99, 0.02)
    played = run["played"]
    c("it ends by itself, saying it played and that the arm is at rest with its motors off",
      played["source"] == "None" and played["status"].startswith("Played wave. The arm is back at rest and its motors are off. Supply voltage:"), played["status"])
    c("... which is not a warning", played["status_is_warning"] == "0", played["status_is_warning"])
    c("the page is the recording's again", played["page"] == "Recording" and "Play" in controls(played), played["controls"])
    c("the script finished cleanly", "[arm] finished with exit code 0" in run.out, run.out[-300:])
    c("the Stop button stops it early, back at rest", run["stopped"]["status"].startswith("Stopped early. The arm is back at rest and its motors are off."), run["stopped"]["status"])


def live_arm(c, root, port):
    """Live arm, on pretend servos; and what is said when the arm cannot be read."""
    folder = make_folder(root, "live", {"wave": wave(4)})
    run = simulate(folder, port, [
        "click-on Live arm", "wait 0.3", "state connecting", "wait 2.4", "state live", "wait 1.0", "state live_on",
        "click-on Stop", "wait 0.3", "state stopped", "quit",
    ])
    c.ran_clean(run)
    c("Live arm starts at once", run["connecting"]["source"] == "Live", run["connecting"]["source"])
    live = run["live"]
    c("samples arrive at about 120 a second", 95 < number(live, "samples_per_second") < 130, live["samples_per_second"])
    c("the message box says so", live["status"].startswith("Live: following the real arm, 1") and live["status"].endswith(" samples a second."), live["status"])
    c("the chip says Live arm", live["following"] == "Live arm", live["following"])
    c("none are lost", live["samples_lost"] == "0" and live["samples_malformed"] == "0", (live["samples_lost"], live["samples_malformed"]))
    c("a sample is a few milliseconds old when it is drawn", 0 <= number(live, "latency_ms") < 40, live["latency_ms"])
    c("the main page offers Stop", "Stop" in controls(live), live["controls"])
    c("the arm on screen moves with the arm", numbers(live, "last_sample")[ELBOW] != numbers(run["live_on"], "last_sample")[ELBOW], live["last_sample"])
    c("... and shows what the servos say", abs(numbers(live, "last_sample")[GRIPPER] - 0.5) < 1e-6, live["last_sample"])
    c("Stop stops it", run["stopped"]["source"] == "None", run["stopped"]["source"])

    # The arm is not plugged in: the script says so and ends.
    broken = make_folder(root, "live_no_arm", {"wave": wave(4)})
    script = broken / "streamer" / "stream_angles.py"
    script.write_text(f"#!{sys.executable}\nimport sys\nsys.exit(\"No USB serial port found. Is the arm's controller board plugged in?\")\n")
    run = simulate(broken, port, ["click-on Live arm", "wait 1.5", "state failed", "click-on wave", "click-on Move the real arm", "click-on Play", "wait 1.5",
                                  "state play_failed", "quit"])
    c.ran_clean(run)
    failed = run["failed"]
    c("with no arm, Live arm stops and gives the script's reason, in amber",
      (failed["source"], failed["status"], failed["status_is_warning"]) == ("None", "Live stopped: No USB serial port found. Is the arm's controller board plugged in?", "1"),
      (failed["source"], failed["status"]))
    c("a playback that fails gives its reason too",
      run["play_failed"]["status"].startswith("Could not play wave: No USB serial port found") and run["play_failed"]["status_is_warning"] == "1", run["play_failed"]["status"])

    # The script itself is missing.
    script.unlink()
    run = simulate(broken, port, ["click-on Live arm", "wait 1.0", "state missing", "quit"])
    c.ran_clean(run)
    c("a script that is not there is reported, in amber, and nothing runs", run["missing"]["source"] == "None" and run["missing"]["status_is_warning"] == "1",
      run["missing"]["status"])


def command_line(c, root, port):
    """The options: starting with a source, a fixed pose, where the camera starts, and the ways of failing."""
    folder = make_folder(root, "options", {"wave": wave(4)})
    run = simulate(folder, port, ["wait 1.5", "state s", "quit"], ["--play", "wave"])
    c.ran_clean(run)
    c("--play NAME starts playing it at once", (run["s"]["source"], run["s"]["playing"]) == ("Recording", "wave") and number(run["s"], "play_at") > 0.5,
      (run["s"]["source"], run["s"]["play_at"]))
    run = simulate(folder, port, ["wait 2.5", "state s", "quit"], ["--live"])
    c.ran_clean(run)
    c("--live starts following the arm at once", run["s"]["source"] == "Live" and number(run["s"], "samples_per_second") > 90, (run["s"]["source"], run["s"]["samples_per_second"]))

    run = simulate(folder, port, ["wait 0.3", "state s", "key 2", "key p", "wait 0.4", "state side", "key esc"], ["--pose", 10, -20, 30, 40, 50, 0.5])
    c("--pose holds that pose, and Esc quits", run.code == 0, f"exit {run.code}: {run.err[-200:]}")
    wanted = [math.radians(v) for v in (10, -20, 30, 40, 50)] + [0.5]
    c("... the pose given, in degrees", max(abs(a - b) for a, b in zip(numbers(run["s"], "last_sample"), wanted)) < 1e-9, run["s"]["last_sample"])
    c("... with no menu", run["s"]["controls"] == "", run["s"]["controls"])
    c("... the view keys still working", abs(number(run["side"], "heading_deg") - 90) < 1e-6, run["side"]["heading_deg"])
    shots = list((folder / "shots").glob("*.png"))
    width, height = (int(v) for v in run["s"]["window"].split())
    size = png_size(shots[0]) if len(shots) == 1 else (0, 0)
    c("... and P saving the view, which is then the whole window", size[0] >= width and size[0] * height == size[1] * width, [png_size(p) for p in shots])

    run = simulate(folder, port, ["state s", "quit"], ["--view", 30, 20])
    a, e = math.radians(30), math.radians(20)
    eye = [LOOKED_AT[0] + math.cos(e) * math.cos(a), LOOKED_AT[1] + math.cos(e) * math.sin(a), LOOKED_AT[2] + math.sin(e)]
    c("--view puts the camera that far round and above", max(abs(g - w) for g, w in zip(numbers(run["s"], "eye"), eye)) < 1e-9, run["s"]["eye"])
    run = simulate(folder, port, ["state s", "key 1", "key r", "state reset", "quit"], ["--camera", 1, 0, 0.5, 0, 0, 0.1, 45])
    c("--camera puts it exactly", numbers(run["s"], "eye") == [1, 0, 0.5], run["s"]["eye"])
    c("... looking at the point given", abs(abs(number(run["s"], "heading_deg")) - 180) < 1e-6 and abs(number(run["s"], "pitch_deg") + degrees(math.atan2(0.4, 1))) < 1e-6,
      (run["s"]["heading_deg"], run["s"]["pitch_deg"]))
    c("... and R comes back to it", run["reset"]["eye"] == run["s"]["eye"] and run["reset"]["pitch_deg"] == run["s"]["pitch_deg"], run["reset"]["eye"])

    picture = folder / "one.png"
    run = simulate(folder, port, [], ["--after", 0.5, "--screenshot", picture])
    c("--screenshot saves a picture and quits", run.code == 0 and picture.exists() and png_size(picture)[0] >= 1280, f"exit {run.code}")
    c("... after waiting as long as --after says", run.out.count("Saved") == 1 and float(run.out.split(" frames in ")[1].split(" s")[0]) >= 0.5, run.out[-200:])

    run = simulate(folder, port, ["wait 0.5", "key esc"])
    c("Esc on the main page quits", run.code == 0, f"exit {run.code}")
    run = simulate(folder, port, ["wait 0.5", "close"])
    c("closing the window quits", run.code == 0, f"exit {run.code}")
    c("the rates are printed on the way out", "Drew " in run.out and "Received 0 samples" in run.out, run.out[-200:])

    # The same port twice: the second simulator says why it cannot start.
    first = subprocess.Popen([str(SIMULATOR), "--port", str(port), "--streamer", str(folder / "streamer"), "--do", "wait 2.5; quit"],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)
    second = simulate(folder, port, ["quit"])
    first.wait(timeout=30)
    c("a second simulator on the same port refuses to start", second.code == 1 and "Is another simulator" in second.err, f"exit {second.code}: {second.err.strip()[-120:]}")

    done = subprocess.run([str(SIMULATOR), "--no-such-option"], capture_output=True, text=True)
    c("an option it does not know prints how to use it, as an error", done.returncode == 2 and done.stderr.startswith("Usage: simulator"), f"exit {done.returncode}")
    done = subprocess.run([str(SIMULATOR), "--help"], capture_output=True, text=True)
    c("--help prints the same on standard output", done.stdout.startswith("Usage: simulator") and "--do" in done.stdout and "--check-table" in done.stdout and "--check-self" in done.stdout, done.stdout[:40])
    done = subprocess.run([str(SIMULATOR), "--urdf", str(folder / "none.urdf")], capture_output=True, text=True)
    c("a robot description that is not there is an error", done.returncode == 1 and done.stderr.strip(), f"exit {done.returncode}: {done.stderr.strip()[:80]}")
    bad_map = folder / "map.txt"
    bad_map.write_text("shoulder_pan 1 0\n")
    done = subprocess.run([str(SIMULATOR), "--joint-map", str(bad_map)], capture_output=True, text=True)
    c("a joint map that misses a joint is an error", done.returncode == 1 and done.stderr.strip(), f"exit {done.returncode}: {done.stderr.strip()[:80]}")
    run = simulate(folder, port, ["wait 0.3", "click-on No such button", "wait 0.3", "quit"])
    c("a step that names nothing on screen fails the run", run.code == 3 and 'nothing on screen is labelled "No such button"' in run.err, f"exit {run.code}")
    run = simulate(folder, port, ["dance", "quit"])
    c("a step it does not know fails the run", run.code == 3 and 'could not do "dance' in run.err, f"exit {run.code}")


def rendering(c, root, port):
    """The picture itself: that the arm, the platform, the ground and the sky are drawn, and drawn the same every time."""
    folder = make_folder(root, "rendering", {"wave": wave(4)})

    def picture(name, *pose, view=(-55, 17)):
        path = folder / f"{name}.png"
        done = subprocess.run([str(SIMULATOR), "--pose", *[str(v) for v in pose], "--view", str(view[0]), str(view[1]), "--after", "0.3", "--screenshot", str(path)],
                              capture_output=True, text=True, timeout=60)
        assert done.returncode == 0, done.stderr
        return png_pixels(path)

    def differing(a, b):
        """Where two pictures of the same size differ: how many pixels, and the box they lie in."""
        spots = [(x, y) for y, (row_a, row_b) in enumerate(zip(a[2], b[2])) if row_a != row_b
                 for x in range(a[0]) if row_a[3 * x:3 * x + 3] != row_b[3 * x:3 * x + 3]]
        if not spots:
            return 0, None
        return len(spots), (min(x for x, _ in spots), min(y for _, y in spots), max(x for x, _ in spots), max(y for _, y in spots))

    up = (0, 0, 0, 0, 0, 0.5)
    first, second = picture("first", *up), picture("second", *up)
    width, height, rows = first
    c("the same pose from the same place is drawn exactly the same, every pixel", differing(first, second)[0] == 0, differing(first, second))

    def pixel(x, y):  # as fractions of the picture, from its top left
        row = rows[min(height - 1, int(y * height))]
        at = 3 * min(width - 1, int(x * width))
        return row[at], row[at + 1], row[at + 2]

    sky, ground = pixel(0.5, 0.02), pixel(0.05, 0.97)
    c("the top of the picture is sky: light, and no redder than it is blue", min(sky) > 150 and sky[2] >= sky[0], sky)
    c("the bottom is ground: darker than the sky, and bluish grey", sum(ground) < sum(sky) - 90 and ground[2] > ground[0], ground)
    colours = {pixel(x / 20, y / 20) for x in range(20) for y in range(20)}
    c("the picture is not one flat colour", len(colours) > 40, f"{len(colours)} different colours at 400 spots")
    # The arm's printed parts are white and its servos black: both must be there, near the middle.
    middle = [pixel(0.3 + 0.4 * x / 80, 0.15 + 0.6 * y / 80) for x in range(80) for y in range(80)]
    white = sum(1 for r, g, b in middle if min(r, g, b) > 225)
    black = sum(1 for r, g, b in middle if max(r, g, b) < 45)
    c("the arm's white parts are drawn", white > 60, f"{white} of 6400 spots near the middle are white")
    c("... and its black servos", black > 10, f"{black} of 6400 spots near the middle are black")

    folded = picture("folded", 0, -94, 97, 79, 86, 0.13)
    count, box = differing(first, folded)
    c("a different pose is a different picture", count > 0.01 * width * height, f"{count} pixels differ")
    c("... the same along the top and down the left, where only sky and ground are", box is not None and box[0] > 0.05 * width and box[1] > 0.02 * height,
      f"the pixels that differ lie in {box} of {width} x {height}")
    grip = picture("grip", 0, 0, 0, 0, 0, 1.0)
    count, box = differing(first, grip)
    c("opening the gripper changes only a small part of the picture", 0 < count < 0.02 * width * height, f"{count} pixels differ, in {box}")
    turned = picture("turned", 40, 0, 0, 0, 0, 0.5)
    c("so does turning the shoulder, more of it", differing(first, turned)[0] > count, differing(first, turned)[0])
    side = picture("side", *up, view=(-90, 12))
    c("the same pose from somewhere else is a different picture", differing(first, side)[0] > 0.05 * width * height, differing(first, side)[0])
    # The arm throws a shadow on the platform: under the raised arm, spots of the platform are darker than the platform in the open.
    top = picture("top", *up, view=(-90, 89))
    width, height, rows = top
    platform = [pixel(0.2 + 0.6 * x / 60, 0.3 + 0.4 * y / 60) for x in range(60) for y in range(60)]
    greys = sorted(sum(p) for p in platform if max(p) - min(p) < 25 and 250 < sum(p) < 720)
    c("seen from above, the platform has lit parts and parts in the arm's shadow", len(greys) > 500 and greys[-1] - greys[len(greys) // 20] > 60,
      f"{len(greys)} grey spots, from {greys[len(greys) // 20] if greys else 0} to {greys[-1] if greys else 0} in brightness")

    # With the menu: the panel is where it should be, and the view is not under it.
    run = simulate(folder, port, ["shot menu", "wait 0.3", "quit"])
    c.ran_clean(run)
    width, height, rows = png_pixels(folder / "menu.png")
    points = max(1, width // 1280)  # pixels to a point: 2 on a Retina screen
    panel = [pixel(x, y) for x in (0.80, 0.9, 0.99) for y in (0.5, 0.7)]  # empty parts of the panel
    c("the panel is one flat dark grey", len(set(panel)) == 1 and max(panel[0]) - min(panel[0]) <= 2 and 40 < panel[0][0] < 110, panel[0])
    c("the 3D view beside it is not", len({pixel(x / 30 * 0.74, y / 30) for x in range(30) for y in range(30)}) > 40, "")
    c("the picture is the whole window", (width, height) == (1280 * points, 800 * points), (width, height))


def video(c, root, port):
    """Recording a video of the window: V and the button, the file it leaves, and what happens to one left running."""
    folder = make_folder(root, "video", {"wave": wave(8)})
    videos = folder / "videos"
    run = simulate(folder, port, [
        "click-on wave", "click-on Move the real arm", "click-on Play", "wait 0.5", "state before",
        "key v", "wait 0.5", "state filming", "wait 2.5", "state filming_on", "key v", "wait 0.6", "state saved",
        "click-on Record video (V)", "wait 1.5", "state filming_again", "click-on Stop video (V)", "wait 0.6", "state saved_again",
        "key v", "wait 1.0", "quit",  # one left running when the simulator quits is finished and kept
    ])
    c.ran_clean(run)
    c("no video is being recorded to begin with", run["before"]["filming"] == "0" and "Record video (V)" in controls(run["before"]), run["before"]["filming"])
    filming = run["filming"]
    c("V starts one", filming["filming"] == "1", filming["filming"])
    c("the button becomes Stop video", "Stop video (V)" in controls(filming) and "Record video (V)" not in controls(filming), filming["controls"])
    took = number(run["filming_on"], "time") - number(filming, "time")
    pictures = int(run["filming_on"]["video_pictures"]) - int(filming["video_pictures"])
    c("it takes pictures at up to sixty a second", 30 * took < pictures <= 62 * took, f"{pictures} pictures in {took:.2f} s")
    c("the simulator keeps its frame rate while recording", number(run["filming_on"], "fps") > 50, run["filming_on"]["fps"])
    saved = run["saved"]
    c("V again stops it", saved["filming"] == "0" and "Record video (V)" in controls(saved), saved["filming"])
    c("the view says what was saved and how long it is", saved["toast"].startswith("Saved videos/so101-20") and saved["toast"].endswith(".mp4 (0:03)"), saved["toast"])
    c("the button starts one too", run["filming_again"]["filming"] == "1", run["filming_again"]["filming"])
    c("... and stops it", run["saved_again"]["filming"] == "0" and run["saved_again"]["toast"].startswith("Saved videos/"), run["saved_again"]["toast"])
    files = sorted(videos.glob("*.mp4"))
    c("three videos were saved, the last when the simulator quit", len(files) == 3 and "the simulator was closed" in run.out, [f.name for f in files])
    width, height = (int(v) for v in run["before"]["window"].split())
    for file in files:
        data = file.read_bytes()
        c(f"{file.name} is an MPEG-4 file with its index written", data[4:8] == b"ftyp" and b"moov" in data and b"avc1" in data, f"{len(data)} bytes")
    probe = shutil.which("ffprobe")
    if probe and files:  # not needed, but if it is installed, ask it what is in the first one
        said = subprocess.run([probe, "-v", "error", "-show_entries", "stream=codec_name,width,height,nb_frames:format=duration", "-of", "default=nw=1", str(files[0])],
                              capture_output=True, text=True).stdout
        facts = dict(line.split("=") for line in said.strip().split("\n") if "=" in line)
        c("it is H.264", facts.get("codec_name") == "h264", facts)
        c("the size of the window, in whole pixels", int(facts["width"]) % width == 0 and int(facts["width"]) * height == int(facts["height"]) * width, facts)
        c("as long as it was recorded for", abs(float(facts["duration"]) - 3.25) < 0.6, facts["duration"])
        c("with every picture taken in it", abs(int(facts["nb_frames"]) - int(run["filming_on"]["video_pictures"])) < 40, facts["nb_frames"])


def tools(c, root, port):
    """The checks the simulator makes without a window: a recording against the table and against the arm itself, and the solver."""
    folder = make_folder(root, "tools", {"wave": wave(4)})
    demo = STREAMER / "recordings" / "demo.txt"
    if demo.exists():
        done = subprocess.run([str(SIMULATOR), "--check-table", "demo"], capture_output=True, text=True)
        c("--check-table finds the demonstration clear of the table", done.returncode == 0 and "stays clear of the table in all" in done.stdout, done.stdout.strip().split(": ")[-1])
    # A recording that lifts the shoulder with the elbow folded: the gripper goes through the table.
    through = folder / "through.txt"
    samples = []
    for n in range(240):
        pose = list(REST)
        pose[LIFT] = REST[LIFT] + math.radians(60) * n / 239
        samples.append((1000 + n / 120, pose))
    write_recording(through, samples)
    done = subprocess.run([str(SIMULATOR), "--check-table", str(through)], capture_output=True, text=True)
    said = done.stdout.strip().split(": ")[-1]
    c("--check-table finds one that goes through it", done.returncode == 1 and "is in the table in" in said and "deepest" in said, said)
    deepest = float(said.split("deepest ")[1].split(" mm")[0])
    c("... and by a believable amount", 5 < deepest < 300, f"{deepest} mm")
    done = subprocess.run([str(SIMULATOR), "--check-table", "no such recording"], capture_output=True, text=True)
    c("--check-table on a recording that is not there is an error", done.returncode == 1 and "No recording at" in done.stderr, done.stderr.strip()[:80])
    empty = folder / "empty.txt"
    empty.write_text("# so101-angles v1\n")
    done = subprocess.run([str(SIMULATOR), "--check-table", str(empty)], capture_output=True, text=True)
    c("... and so is one with no samples", done.returncode == 1 and "has no samples" in done.stderr, done.stderr.strip()[-40:])

    if demo.exists():
        done = subprocess.run([str(SIMULATOR), "--check-self", "demo"], capture_output=True, text=True)
        c("--check-self finds the demonstration clear of itself", done.returncode == 0 and "stays clear of itself in all" in done.stdout, done.stdout.strip().split(": ")[-1])
    # A recording that opens the arm out and then folds the elbow right back: the gripper goes through the base.
    folding = folder / "folding.txt"
    opened = list(REST)
    opened[LIFT], opened[ELBOW] = math.radians(-9.5), math.radians(-48.7)
    samples = [(1000 + n / 120, [a + (b - a) * n / 239 for a, b in zip(REST, opened)]) for n in range(240)]
    for n in range(240):
        pose = list(opened)
        pose[ELBOW] = opened[ELBOW] + (math.radians(97) - opened[ELBOW]) * n / 239
        samples.append((1002 + n / 120, pose))
    write_recording(folding, samples)
    done = subprocess.run([str(SIMULATOR), "--check-self", str(folding)], capture_output=True, text=True)
    said = done.stdout.strip().split(": ")[-1]
    c("--check-self finds one that goes into itself", done.returncode == 1 and "is in itself in" in said and "deepest" in said, said)
    c("... and says which two parts", "base_link" in said and "gripper_link" in said, said)
    deepest = float(said.split("deepest ")[1].split(" mm")[0])
    c("... and by a believable amount", 3 < deepest < 40, f"{deepest} mm")
    done = subprocess.run([str(SIMULATOR), "--check-table", str(folding)], capture_output=True, text=True)
    c("... though it never touches the table", done.returncode == 0 and "stays clear of the table" in done.stdout, done.stdout.strip().split(": ")[-1])
    done = subprocess.run([str(SIMULATOR), "--check-self", "no such recording"], capture_output=True, text=True)
    c("--check-self on a recording that is not there is an error", done.returncode == 1 and "No recording at" in done.stderr, done.stderr.strip()[:80])

    done = subprocess.run([str(SIMULATOR), "--check-ik", "400"], capture_output=True, text=True)
    c("--check-ik passes its own bar", done.returncode == 0, done.stdout.strip()[-200:])
    followed = float(done.stdout.split("all the way in ")[1].split("(")[1].split("%")[0])
    anywhere = float(done.stdout.split("and in ")[1].split("(")[1].split("%")[0])
    c("the solver follows a moving target in at least nine cases in ten", followed >= 90, f"{followed}%")
    c("... and reaches a far-off one nearly always once other starting shapes are tried", anywhere >= 98, f"{anywhere}%")
    c("... never leaving a joint outside its limits", "No joint ever left its limits." in done.stdout, "")
    again = subprocess.run([str(SIMULATOR), "--check-ik", "400"], capture_output=True, text=True)
    c("the check gives the same answer every time", again.stdout == done.stdout, "")

    done = subprocess.run([str(SIMULATOR), "--dump-fk", "--pose", "0", "0", "0", "0", "0", "0"], capture_output=True, text=True)
    lines = done.stdout.strip().split("\n")
    c("--dump-fk prints a name and a 4 by 4 matrix for each of the eight links", done.returncode == 0 and len(lines) == 8 * 5, len(lines))
    c("... with the base at the origin", lines[0] == "base_link" and [float(v) for v in lines[1].split()] == [1, 0, 0, 0], lines[:2])


SCENARIOS = [
    idle_views_pictures, playback_on_screen, rename_and_delete, long_list, record_by_hand, record_with_sliders, pose_on_screen,
    drive_the_arm, close_while_driving, play_on_the_arm, play_on_the_arm_to_the_end, live_arm, command_line, rendering, video, tools,
]


def main() -> int:
    if not SIMULATOR.exists():
        sys.exit(f"No simulator at {SIMULATOR}. Build it first: cmake -S simulator -B simulator/build && cmake --build simulator/build")
    words = [word for word in sys.argv[1:] if not word.startswith("-")]  # -v lists every check, not only the failures
    wanted = [s for s in SCENARIOS if not words or any(word in s.__name__ for word in words)]
    if not wanted:
        sys.exit("No scenario of that name. They are: " + ", ".join(s.__name__ for s in SCENARIOS))
    root = pathlib.Path(tempfile.mkdtemp(prefix="so101-menu-test-"))
    started = time.perf_counter()

    def run(job):
        index, scenario = job
        checks = Checks(scenario.__name__)
        try:
            scenario(checks, root, 18440 + index)
        except Exception:  # a scenario that falls over has failed, and says where
            checks("the scenario ran to its end", False, traceback.format_exc().strip().split("\n")[-1] + " | " + traceback.format_exc().strip().split("\n")[-3].strip())
        return checks

    print(f"Running {len(wanted)} scenarios, four at a time. Simulator windows will open and close; leave them alone.")
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        finished = list(pool.map(run, enumerate(wanted)))

    failed = total = 0
    for checks in finished:
        bad = [r for r in checks.results if not r[1]]
        total += len(checks.results)
        failed += len(bad)
        print(f"\n{checks.scenario}: {len(checks.results) - len(bad)} of {len(checks.results)} checks passed")
        for what, ok, seen in checks.results:
            if not ok or "-v" in sys.argv:
                print(f"  {'ok  ' if ok else 'FAIL'}  {what}" + (f"\n        saw: {seen}" if seen and not ok else ""))

    # The stand-ins that drive pretend motors finish by themselves; wait for them before clearing up.
    deadline = time.time() + 45
    while time.time() < deadline:
        listed = subprocess.run(["ps", "-axo", "command"], capture_output=True, text=True).stdout
        if str(root) not in listed:
            break
        time.sleep(1)
    if failed:
        print(f"\n{failed} of {total} checks FAILED in {time.perf_counter() - started:.0f} s. What each scenario wrote is kept in {root}")
        return 1
    shutil.rmtree(root, ignore_errors=True)
    print(f"\nAll {total} menu checks passed in {time.perf_counter() - started:.0f} s.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
