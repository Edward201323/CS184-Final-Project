#!/usr/bin/env python3
"""Write streamer/recordings/wave.txt: the opening shot of the final video.

    python streamer/make_wave.py

The arm unfolds from rest and turns side on, so that from in front it stands
like a raised forearm and hand, jaw open. Then it waves hello: the elbow tips
the forearm from side to side and the wrist tips the hand further each way.
After that it folds itself away. The video uses the first fifteen seconds,
played at one and a half times the speed, on screen only, seen from in front.

It is made by the same code as the demonstration (make_demo.py), so it keeps
every joint under its speed cap, starts and ends folded at rest inside the
arm's calibrated range, and is checked against the table. No arm is involved
in making it.
"""

import sys

import make_demo as M

M.NAME = "wave"
# Shoulder pan, shoulder lift, elbow, wrist flex and wrist roll in degrees, the gripper 0 (closed) to 1 (open),
# then how long to stay there in seconds; None means sweep straight through.
LEFT = (90, -40, -14, 26, 0, 0.9, None)    # the forearm tipped one way, the hand further
RIGHT = (90, -40, -48, -26, 0, 0.9, None)  # and the other way
M.POSES = [
    ("rest", 0.2),
    (1.6, -88, 92, 40, 70, 0.13, None),    # the gripper tips up off the table first
    (30, -70, 50, 30, 40, 0.4, None),      # rise, turning side on
    *[LEFT, RIGHT] * 8,
    (90, -40, -35, 0, 0, 0.9, 0.3),        # stand straight
    (0, -45, 45, 45, 40, 0.3, None),       # turn back
    (1.6, -88, 92, 40, 70, 0.13, None),    # fold away
    ("rest", 0.3),
]

if __name__ == "__main__":
    sys.exit(M.main())
