"""Cut the final video from the clips in this folder.

    python submission-videos/make_video.py                # draft with captions
    python submission-videos/make_video.py --no-captions  # once the voices are in

It writes videos/final_video.mp4 (1920 x 1080, 1:35). Anything missing gets a
stand-in with a red "STAND-IN" tag, so a draft can always be made:

  footage/0.00-0.12.mov (or .mp4)   the real arm moved by hand with the screen in shot
  footage/0.12-0.27_*.jpg           build photos, shown in name order (any number)
  footage/1.25-1.35.jpg             a level side photo of the real arm at rest
  voice/0.00.m4a, voice/0.12.m4a, voice/0.27.m4a, voice/0.39.m4a,
  voice/0.52.m4a, voice/1.00.m4a, voice/1.10.m4a, voice/1.25.m4a
                                    each speaker's line, named by when it starts
                                    (.m4a, .mp3, .wav, .mov and .mp4 all work)

Needs ffmpeg and Pillow. Nothing here touches the simulator or the arm.
"""

import argparse
import pathlib
import shutil
import subprocess
import tempfile

from PIL import Image, ImageDraw, ImageFont

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE.parent / "videos" / "final_video.mp4"
FFMPEG = shutil.which("ffmpeg") or "/opt/homebrew/bin/ffmpeg"
W, H, FPS = 1920, 1080, 30
DARK = "0x18222D"
BOLD = "/System/Library/Fonts/Supplemental/Arial Bold.ttf"
PLAIN = "/System/Library/Fonts/Supplemental/Arial.ttf"

# The script, from the Google Doc: when each line starts, how long it has, who says it.
LINES = [
    (0, 12, "Rachael", "Hi! This is our SO-101 robot arm, and that's its twin on screen. Move the real one, and the other one follows in real time."),
    (12, 15, "Edward", "We started with an empty repo and no robot, so we 3D printed an arm and assembled it from sourced parts. Libraries handle the window, XML parsing, and motor reads. The rest was written for this project."),
    (27, 12, "Kevin", "So how does it work? Our loader reads the arm's open URDF and meshes, then our forward kinematics turns six joint angles into where each link goes."),
    (39, 13, "Jacob", "Those angles come in 120 times a second over a local socket, so drawing never waits on the motors. Then the renderer adds physically based shading, soft shadows, and sky lighting."),
    (52, 8, "Rachael", "You can also record a motion by hand, then play it back on screen with the same timing."),
    (60, 10, "Edward", "Or just drag this ball, and inverse kinematics works out the joints. And no, the on-screen arm can't go through the table."),
    (70, 15, "Kevin", "Now the numbers. Reading all six servos takes about a millisecond. We draw at 109 frames a second, and each reading is drawn about 5 milliseconds after it's taken, so there's no visible delay. And our forward kinematics matches a reference to under a nanometer."),
    (85, 10, "Jacob", "The hardest part was the hardware: a weak power supply, and a model fitted from one photo. But graphics is more fun when you can touch it."),
]
VOICE_NAMES = ["0.00", "0.12", "0.27", "0.39", "0.52", "1.00", "1.10", "1.25"]
TOTAL = 95


def run(*args: str) -> None:
    subprocess.run([FFMPEG, "-v", "error", "-y", *args], check=True)


def first(pattern: str) -> pathlib.Path | None:
    found = sorted(p for p in HERE.glob(pattern) if not p.name.startswith("."))
    return found[0] if found else None


def encode(out: pathlib.Path, inputs: list[str], chain: str, seconds: float) -> None:
    """One piece of the video, at the final size and frame rate, with no sound."""
    run(*inputs, "-filter_complex", f"{chain},setsar=1,fps={FPS},format=yuv420p[v]", "-map", "[v]", "-t", f"{seconds}",
        "-c:v", "libx264", "-crf", "16", "-preset", "veryfast", "-an", str(out))


def fill(src, start, seconds, out, y=0.5, extra=""):
    """A clip scaled to cover the frame; `y` picks which part of its height is kept (0 top, 1 bottom)."""
    encode(out, ["-ss", f"{start}", "-i", str(src)],
           f"[0:v]scale={W}:{H}:force_original_aspect_ratio=increase,crop={W}:{H}:(iw-{W})/2:(ih-{H})*{y}{extra}", seconds)


def fit(src, start, seconds, out):
    """A clip shown whole, with dark bars at the sides, held on its last frame if it is short."""
    encode(out, ["-ss", f"{start}", "-i", str(src)],
           f"[0:v]scale=-2:{H},pad={W}:{H}:(ow-iw)/2:0:color={DARK},tpad=stop_mode=clone:stop_duration=30", seconds)


def still(src, seconds, out, cover=False, y=0.5):
    """A picture held on screen. A card fills the frame; a photo sits on a blurred copy of itself."""
    src_size = Image.open(src).size
    if cover or abs(src_size[0] / src_size[1] - W / H) < 0.02:
        chain = f"[0:v]scale={W}:{H}:force_original_aspect_ratio=increase,crop={W}:{H}:(iw-{W})/2:(ih-{H})*{y}"
    else:
        chain = (f"[0:v]split[a][b];[a]scale={W}:{H}:force_original_aspect_ratio=increase,crop={W}:{H},gblur=sigma=40,"
                 f"eq=brightness=-0.18[bg];[b]scale=-2:{H - 60}[fg];[bg][fg]overlay=(W-w)/2:(H-h)/2")
    encode(out, ["-loop", "1", "-framerate", f"{FPS}", "-i", str(src)], chain, seconds)


def side_by_side(left, right, seconds, out):
    encode(out, ["-loop", "1", "-framerate", f"{FPS}", "-i", str(left), "-loop", "1", "-framerate", f"{FPS}", "-i", str(right)],
           f"[0:v]scale={W // 2}:{H}:force_original_aspect_ratio=increase,crop={W // 2}:{H}[l];"
           f"[1:v]scale={W // 2}:{H}:force_original_aspect_ratio=increase,crop={W // 2}:{H}[r];[l][r]hstack", seconds)


def wrap(draw, text, font, width):
    lines, line = [], ""
    for word in text.split():
        trial = f"{line} {word}".strip()
        if draw.textlength(trial, font=font) <= width or not line:
            line = trial
        else:
            lines.append(line)
            line = word
    return lines + [line]


def caption_picture(path, speaker, text):
    image = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    draw = ImageDraw.Draw(image)
    font, small = ImageFont.truetype(PLAIN, 40), ImageFont.truetype(BOLD, 26)
    lines = wrap(draw, text, font, 1500)
    width = max(draw.textlength(line, font=font) for line in lines)
    height = 54 * len(lines)
    left, top = (W - width) / 2, H - 70 - height
    draw.rounded_rectangle((left - 30, top - 18, left + width + 30, top + height + 14), 16, fill=(16, 22, 30, 205))
    for i, line in enumerate(lines):
        draw.text(((W - draw.textlength(line, font=font)) / 2, top + i * 54), line, font=font, fill="white")
    tag = draw.textlength(speaker, font=small)
    draw.rounded_rectangle((left - 30, top - 64, left - 30 + tag + 28, top - 24), 10, fill=(31, 127, 191, 235))
    draw.text((left - 16, top - 59), speaker, font=small, fill="white")
    image.save(path)


def tag_picture(path, text):
    image = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    draw = ImageDraw.Draw(image)
    font = ImageFont.truetype(BOLD, 30)
    width = draw.textlength(text, font=font)
    draw.rounded_rectangle((W - width - 80, 36, W - 40, 92), 10, fill=(200, 40, 40, 235))
    draw.text((W - width - 60, 47), text, font=font, fill="white")
    image.save(path)


def chunks(text, most=13):
    """The line cut into caption-sized pieces at sentence ends and commas."""
    pieces, piece = [], []
    for word in text.split():
        piece.append(word)
        ends = word[-1] in ".?!" or (word[-1] in ",:" and len(piece) >= 6)
        if len(piece) >= most or (ends and len(piece) >= 4):
            pieces.append(" ".join(piece))
            piece = []
    if piece:
        if pieces and len(piece) < 4:
            pieces[-1] += " " + " ".join(piece)
        else:
            pieces.append(" ".join(piece))
    return pieces


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--no-captions", action="store_true", help="leave the words off the picture")
    parser.add_argument("--out", default=str(OUT))
    args = parser.parse_args()
    work = pathlib.Path(tempfile.mkdtemp(prefix="so101-video-"))
    parts, stand_ins, missing = [], [], []

    def part(name):
        parts.append(work / f"{len(parts):02d}_{name}.mp4")
        return parts[-1]

    spare = HERE / "spare_full_demo_view_only.mp4"

    # 0:00-0:12  the real arm and the screen together
    shot = first("footage/0.00-0.12.*")
    if shot:
        fill(shot, 0, 12, part("arm_and_screen"))
    else:
        fill(spare, 8, 12, part("arm_and_screen"), y=0.25)
        stand_ins.append((0, 12, "STAND-IN: the real arm with the screen goes here"))
        missing.append("footage/0.00-0.12.mov   the real arm moved by hand with the screen in shot")

    # 0:12-0:27  the build, then the rendered arm
    photos = sorted(p for p in HERE.glob("footage/0.12-0.27*") if p.suffix.lower() in (".jpg", ".jpeg", ".png", ".heic"))
    if not photos:
        photos = [HERE / "0.12-0.27_a_assembled_arm_photo.jpg"]
        stand_ins.append((12, 9, "STAND-IN: build photos go here"))
        missing.append("footage/0.12-0.27_1.jpg ... build photos (printed parts, servos and board, assembled arm)")
    for i, photo in enumerate(photos):
        still(photo, 9 / len(photos), part(f"build_{i}"))
    fill(spare, 0, 6, part("arm_fades_in"), y=0.25, extra=f",fade=t=in:st=0:d=2.5:color={DARK}")

    # 0:27-0:39  how it works
    still(HERE / "0.27-0.39_diagram.png", 12, part("diagram"))

    # 0:39-0:52  the reader and socket, then the renderer close up
    still(HERE / "0.39-0.52_a_diagram_reader_and_socket.png", 5, part("diagram_highlight"))
    fill(HERE / "0.39-0.52_b_closeup_materials_and_shadows.mp4", 4, 8, part("closeup"), y=0.8)

    # 0:52-1:00  replay
    fit(HERE / "0.52-1.00_replay_in_menu.mp4", 2, 8, part("replay"))

    # 1:00-1:10  the gripper ball and the table
    fit(HERE / "1.00-1.10_gripper_ball_then_table.mp4", 0, 10, part("ball"))

    # 1:10-1:25  the numbers
    if shot:
        fill(shot, 12, 4, part("no_delay"))
        still(HERE / "1.10-1.25_a_frame_time_plot.png", 5, part("plot"))
        still(HERE / "1.10-1.25_b_numbers_card.png", 6, part("numbers"))
    else:
        still(HERE / "1.10-1.25_a_frame_time_plot.png", 7, part("plot"))
        still(HERE / "1.10-1.25_b_numbers_card.png", 8, part("numbers"))

    # 1:25-1:35  the arm at rest, then the names
    render, side = HERE / "1.25-1.35_a_render_at_rest_home.jpg", first("footage/1.25-1.35.*")
    if side:
        side_by_side(side, HERE / "1.25-1.35_a_render_at_rest_side.jpg", 5, part("rest"))
    else:
        still(render, 5, part("rest"), cover=True, y=0.6)
        missing.append("footage/1.25-1.35.jpg   a level side photo of the real arm at rest (optional: the render is shown alone)")
    still(HERE / "1.25-1.35_b_names_card.png", 5, part("names"))

    # The title (moved to the top of the frame, clear of the captions), the captions and the stand-in tags.
    overlays = [(HERE / "0.00-0.12_title_overlay.png", 1.0, 11.5, -730)]
    if not args.no_captions:
        for start, seconds, speaker, text in LINES:
            pieces = chunks(text)
            words = sum(len(p.split()) for p in pieces)
            at = start + 0.3
            for i, piece in enumerate(pieces):
                lasts = (seconds - 0.6) * len(piece.split()) / words
                picture = work / f"caption_{start}_{i}.png"
                caption_picture(picture, speaker, piece)
                overlays.append((picture, at, at + lasts, 0))
                at += lasts
    for i, (start, seconds, text) in enumerate(stand_ins):
        picture = work / f"tag_{i}.png"
        tag_picture(picture, text)
        overlays.append((picture, start, start + seconds, 0))

    # Join the pieces in one pass, so the clock runs evenly from 0 to the end, and lay the pictures over them.
    inputs, chain = [], []
    for piece in parts:
        inputs += ["-i", str(piece)]
    chain.append("".join(f"[{i}:v]" for i in range(len(parts))) + f"concat=n={len(parts)}:v=1:a=0[joined]")
    last = "joined"
    for i, (picture, start, end, y) in enumerate(overlays, len(parts)):
        inputs += ["-loop", "1", "-framerate", f"{FPS}", "-t", f"{TOTAL}", "-i", str(picture)]
        chain.append(f"[{last}][{i}:v]overlay=0:{y}:enable='between(t,{start:.2f},{end:.2f})'[v{i}]")
        last = f"v{i}"
    chain.append(f"[{last}]fade=t=in:st=0:d=0.5,fade=t=out:st={TOTAL - 0.7}:d=0.7,format=yuv420p[v]")

    # The voices, each starting at its line's time, over silence.
    voices = [(start, first(f"voice/{name}.*")) for (start, *_), name in zip(LINES, VOICE_NAMES)]
    sound_in = len(parts) + len(overlays)
    inputs += ["-f", "lavfi", "-t", f"{TOTAL}", "-i", "anullsrc=channel_layout=stereo:sample_rate=48000"]
    mix, n = [f"[{sound_in}:a]"], sound_in + 1
    for start, voice in voices:
        if voice:
            inputs += ["-i", str(voice)]
            chain.append(f"[{n}:a]aresample=48000,aformat=channel_layouts=stereo,adelay={start * 1000}:all=1[a{n}]")
            mix.append(f"[a{n}]")
            n += 1
        else:
            missing.append(f"voice/{VOICE_NAMES[[s for s, *_ in LINES].index(start)]}.m4a   {LINES[[s for s, *_ in LINES].index(start)][2]}'s line at {start // 60}:{start % 60:02d}")
    chain.append(f"{''.join(mix)}amix=inputs={len(mix)}:normalize=0:duration=first[a]")

    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    run(*inputs, "-filter_complex", ";".join(chain), "-map", "[v]", "-map", "[a]", "-t", f"{TOTAL}",
        "-c:v", "libx264", "-crf", "19", "-preset", "medium", "-c:a", "aac", "-b:a", "160k", "-movflags", "+faststart", str(out))
    shutil.rmtree(work, ignore_errors=True)
    print(f"Wrote {out}")
    if missing:
        print("Still missing (put each file in submission-videos/ under that name and run this again):")
        for item in missing:
            print("  " + item)


if __name__ == "__main__":
    main()
