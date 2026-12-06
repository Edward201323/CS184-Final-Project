#!/usr/bin/env python3
"""Draw the app's icon, simulator/assets/icon.icns, from a picture the simulator takes of the arm.

    python simulator/tools/make_icon.py

Only needed to change the icon; the one it makes is kept in the project.
Needs the simulator built, Pillow (pip install pillow), and macOS's own
iconutil. A simulator window opens for a moment to take the picture.
"""

import pathlib
import subprocess
import sys
import tempfile

from PIL import Image, ImageDraw

HERE = pathlib.Path(__file__).resolve().parent.parent
SIMULATOR = HERE / "build" / "simulator"
POSE = ["25", "-35", "25", "45", "0", "0.9"]  # shoulder pan, shoulder lift, elbow, wrist flex, wrist roll in degrees; gripper 0-1
CAMERA = ["0.62", "-0.62", "0.42", "0.10", "0.0", "0.16", "34"]  # where it is taken from, and the point looked at


def main() -> int:
    if not SIMULATOR.exists():
        sys.exit(f"No simulator at {SIMULATOR}. Build it first.")
    with tempfile.TemporaryDirectory() as folder:
        folder = pathlib.Path(folder)
        shot = folder / "arm.png"
        subprocess.run([str(SIMULATOR), "--pose", *POSE, "--camera", *CAMERA, "--after", "0.3", "--screenshot", str(shot)],
                       check=True, stdout=subprocess.DEVNULL)
        picture = Image.open(shot).convert("RGB")
        # The middle square of the picture, as large as it comes.
        side = min(picture.size)
        left, top = (picture.width - side) // 2, (picture.height - side) // 2
        square = picture.crop((left, top, left + side, top + side))

        # A macOS icon is a rounded square that leaves a margin on a 1024 canvas.
        canvas, tile, corner = 1024, 824, 185
        art = square.resize((tile, tile), Image.LANCZOS)
        mask = Image.new("L", (tile * 4, tile * 4), 0)  # drawn four times too big, then shrunk, for smooth corners
        ImageDraw.Draw(mask).rounded_rectangle((0, 0, tile * 4 - 1, tile * 4 - 1), radius=corner * 4, fill=255)
        mask = mask.resize((tile, tile), Image.LANCZOS)
        icon = Image.new("RGBA", (canvas, canvas), (0, 0, 0, 0))
        icon.paste(art, ((canvas - tile) // 2, (canvas - tile) // 2), mask)

        # Every size macOS asks for, then its own tool binds them into one file.
        iconset = folder / "icon.iconset"
        iconset.mkdir()
        for points in (16, 32, 128, 256, 512):
            icon.resize((points, points), Image.LANCZOS).save(iconset / f"icon_{points}x{points}.png")
            icon.resize((points * 2, points * 2), Image.LANCZOS).save(iconset / f"icon_{points}x{points}@2x.png")
        target = HERE / "assets" / "icon.icns"
        subprocess.run(["iconutil", "-c", "icns", str(iconset), "-o", str(target)], check=True)
        icon.resize((256, 256), Image.LANCZOS).save(folder / "preview.png")
        if len(sys.argv) > 1:  # a copy of the picture, to look at
            icon.resize((256, 256), Image.LANCZOS).save(sys.argv[1])
    print(f"Saved {target}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
