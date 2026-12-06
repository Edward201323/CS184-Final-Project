#!/usr/bin/env python3
"""Write streamer/recordings/showcase.txt: a short made-up recording for the final video.

    python streamer/make_showcase.py

About twelve seconds, with every joint moving at once: the arm unfolds from
rest, rises to the left as the wrist turns and the jaw opens, sweeps across to
the right at full height, comes down on the far side, and folds itself away.

It is made by the same code as the demonstration (make_demo.py): the poses
below are joined by smooth curves and timed so that no joint goes faster than
its cap, the motion starts and ends folded at rest inside the arm's calibrated
range, and the simulator is asked whether it ever puts the arm into the table.
So it plays on the real arm like any other recording. No arm is involved in
making it.
"""

import sys

import make_demo as M

M.NAME = "showcase"
# Shoulder pan, shoulder lift, elbow, wrist flex and wrist roll in degrees, the gripper 0 (closed) to 1 (open),
# then how long to stay there in seconds; None means sweep straight through.
M.POSES = [
    ("rest", 0.3),
    (1.6, -88, 92, 40, 70, 0.13, None),     # the gripper tips up off the table first
    (-55, -35, 40, 15, -20, 0.6, None),     # rise, turning to the left
    (-30, 15, -20, -25, -100, 0.97, None),  # up high on the left, jaw wide open
    (40, 25, -35, 15, 60, 0.3, None),       # sweep across to the right at full height
    (60, -20, 30, 50, 120, 0.9, None),      # come down on the far side
    (0, -45, 45, 45, 40, 0.3, None),        # swing back to the middle
    (1.6, -88, 92, 40, 70, 0.13, None),     # fold away
    ("rest", 0.3),
]

if __name__ == "__main__":
    sys.exit(M.main())
