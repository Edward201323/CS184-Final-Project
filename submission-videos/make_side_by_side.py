"""Make footage/0.10-0.37.mp4: the real arm beside the simulator, for 0:10 to 0:37 of the video.

    python submission-videos/make_side_by_side.py

  0:10-0:25  left: the phone clip of the motors playing the "showcase" recording
             right: the simulator's own recording of the same take, showing where the real arm is
  0:25-0:37  left: the phone clip of the arm being moved by hand
             right: the simulator's own recording of the same take (Live arm)

The two halves of each part are lined up by the START times below, in seconds
into each source file. Nudge a phone time up to make the real arm earlier
against the screen, down to make it later, and run this again.
The phone clips' sound is left out. Needs ffmpeg and Pillow.
"""

import pathlib
import shutil
import subprocess
import tempfile

from PIL import Image, ImageDraw, ImageFont

HERE = pathlib.Path(__file__).resolve().parent
SOURCES = HERE / "footage" / "sources"
OUT = HERE / "footage" / "0.10-0.37.mp4"
FFMPEG = shutil.which("ffmpeg") or "/opt/homebrew/bin/ffmpeg"
BOLD = "/System/Library/Fonts/Supplemental/Arial Bold.ttf"

# By hand (the second part). The screen clip is already trimmed: it starts 0.7 s into the simulator's recording of the take.
HAND_PHONE, HAND_PHONE_START = SOURCES / "0.25-0.37_phone_physical_demo.mp4", 0.8
HAND_SCREEN, HAND_SCREEN_START = SOURCES / "0.25-0.37_screen_live_arm.mp4", 0.0
# How each phone clip is cut down to its half of the frame (960 x 1080), from the phone's upright 1080 x 1920 picture.
HAND_PHONE_CROP = "crop=1080:1500:0:200,scale=778:1080,pad=960:1080:(ow-iw)/2:0:color=0x18222D"
# The motors playing "showcase" (the first part). The screen clip is already cut to its half of the frame, and
# starts 3.7 s into the simulator's recording of the take (3.5 s on the phone, which started 0.2 s later).
PLAY_PHONE, PLAY_PHONE_START = SOURCES / "0.10-0.25_phone_record_demo.mp4", 3.5
PLAY_SCREEN, PLAY_SCREEN_START = SOURCES / "0.10-0.25_screen_showcase_on_arm.mp4", 0.0
PLAY_PHONE_CROP = "crop=860:968:180:430,scale=960:1080"

HALF_W, H, FPS = 960, 1080, 30


def label(path, left, right):
    image = Image.new("RGBA", (2 * HALF_W, H), (0, 0, 0, 0))
    draw = ImageDraw.Draw(image)
    font = ImageFont.truetype(BOLD, 28)
    for x, words in ((16, left), (HALF_W + 16, right)):
        width = draw.textlength(words, font=font)
        draw.rounded_rectangle((x, 14, x + width + 32, 60), 10, fill=(16, 22, 30, 215))
        draw.text((x + 16, 21), words, font=font, fill="white")
    draw.rectangle((HALF_W - 2, 0, HALF_W + 1, H), fill=(16, 22, 30, 255))
    image.save(path)


def part(out, phone, phone_start, phone_crop, screen, screen_start, screen_x, seconds, tag):
    """One side-by-side piece. Either half holds its last frame if its clip runs out."""
    hold = "tpad=stop_mode=clone:stop_duration=30"
    chain = (f"[0:v]{phone_crop},setsar=1,fps={FPS},{hold}[l];"
             f"[1:v]scale=-2:{H},crop={HALF_W}:{H}:(iw-{HALF_W})*{screen_x}:0,setsar=1,fps={FPS},{hold}[r];"
             f"[l][r]hstack[both];[both][2:v]overlay,format=yuv420p[v]")
    subprocess.run([FFMPEG, "-v", "error", "-y", "-ss", f"{phone_start}", "-i", str(phone), "-ss", f"{screen_start}", "-i", str(screen),
                    "-loop", "1", "-framerate", f"{FPS}", "-i", str(tag), "-filter_complex", chain, "-map", "[v]", "-t", f"{seconds}",
                    "-c:v", "libx264", "-crf", "17", "-preset", "medium", "-an", str(out)], check=True)


def main() -> None:
    work = pathlib.Path(tempfile.mkdtemp(prefix="so101-side-"))
    label(work / "hand.png", "Real arm, moved by hand", "Simulator, following live")
    label(work / "play.png", "Real arm, driven by the simulator", "Simulator, tracking the real arm")
    part(work / "1.mp4", PLAY_PHONE, PLAY_PHONE_START, PLAY_PHONE_CROP, PLAY_SCREEN, PLAY_SCREEN_START, 0.45, 15, work / "play.png")
    part(work / "2.mp4", HAND_PHONE, HAND_PHONE_START, HAND_PHONE_CROP, HAND_SCREEN, HAND_SCREEN_START, 0.42, 12, work / "hand.png")
    subprocess.run([FFMPEG, "-v", "error", "-y", "-i", str(work / "1.mp4"), "-i", str(work / "2.mp4"), "-filter_complex",
                    "[0:v][1:v]concat=n=2:v=1:a=0,format=yuv420p[v]", "-map", "[v]", "-c:v", "libx264", "-crf", "17", "-preset", "medium",
                    "-an", "-movflags", "+faststart", str(OUT)], check=True)
    shutil.rmtree(work, ignore_errors=True)
    print(f"Wrote {OUT}")


if __name__ == "__main__":
    main()
