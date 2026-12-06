"""Summarise and plot one simulator session.

    python measurements/plot.py FRAMES.csv [--recording LIVE.txt] [--refresh 120]
                                [--title "..."] [--out NAME]

FRAMES.csv is what `simulator --frame-log` writes. LIVE.txt, if given, is what
`stream_angles.py live --record` wrote in the same session; its ninth column is
how long each motor read took. Writes NAME_frames.png, and NAME_latency.png
when there are samples in the log, and prints the numbers the report quotes.

The first second is left out of everything: it holds the frames drawn while the
window opens and the meshes are sent to the graphics card.
"""

import argparse
import csv
import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

WARM_UP_S = 1.0
SURFACE, INK, MUTED, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df"
BLUE, ORANGE, AQUA = "#2a78d6", "#eb6834", "#1baf7a"

plt.rcParams.update({
    "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
    "font.family": "Helvetica Neue", "font.size": 11,
    "text.color": INK, "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
    "axes.edgecolor": GRID, "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
    "axes.titlesize": 12, "axes.titleweight": "bold", "axes.titlelocation": "left",
})


def stats(name: str, values: np.ndarray, unit: str = "ms") -> str:
    return (f"{name}: median {np.median(values):.2f} {unit}, mean {values.mean():.2f}, "
            f"95th percentile {np.percentile(values, 95):.2f}, 99th {np.percentile(values, 99):.2f}, "
            f"longest {values.max():.2f} (n = {len(values)})")


def histogram(ax, values, color, upper, bins=60):
    """Bars for values up to `upper`; anything beyond is counted in the last bar."""
    ax.hist(np.clip(values, 0, upper), bins=np.linspace(0, upper, bins + 1), color=color, linewidth=0)
    ax.set_xlim(0, upper)
    ax.set_ylabel("count")
    ax.grid(axis="x", visible=False)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("frames")
    parser.add_argument("--recording")
    parser.add_argument("--refresh", type=float, default=120, help="the screen's refresh rate in Hz")
    parser.add_argument("--title", default="")
    parser.add_argument("--out", help="start of the pictures' names (default: beside the log)")
    args = parser.parse_args()

    out = pathlib.Path(args.out or pathlib.Path(args.frames).with_suffix(""))
    t, frame, work, age = [], [], [], []
    with open(args.frames) as file:
        for row in csv.DictReader(file):
            if float(row["t_s"]) < WARM_UP_S:
                continue
            t.append(float(row["t_s"]))
            frame.append(float(row["frame_ms"]))
            work.append(float(row["work_ms"]))
            age.append(float(row["sample_age_ms"]) if row["sample_age_ms"] else np.nan)
    t, frame, work, age = map(np.array, (t, frame, work, age))
    age = age[~np.isnan(age)]
    refresh_ms = 1000 / args.refresh

    print(f"{args.frames}: {len(frame)} frames over {t[-1] - t[0]:.1f} s, first {WARM_UP_S:g} s left out")
    print(stats("Frame time", frame))
    print(f"Frame rate: median {1000 / np.median(frame):.1f} fps, mean {len(frame) / (t[-1] - t[0]):.1f} fps; "
          f"{(frame > 1000 / 60 + 0.5).mean() * 100:.2f}% of frames slower than 60 fps, "
          f"{(frame > 1.5 * refresh_ms).mean() * 100:.2f}% missed a {args.refresh:g} Hz refresh")
    print(stats("Program's own work per frame", work))
    if len(age):
        print(stats("Sample age at pick-up", age))
        print(f"Frames that drew a new sample: {len(age) / len(frame) * 100:.1f}%")

    # Frame times: over the session, and how they are spread.
    fig, (over_time, spread) = plt.subplots(1, 2, figsize=(11, 3.6), width_ratios=[1.7, 1], constrained_layout=True)
    upper = max(25.0, np.ceil(np.percentile(frame, 99.5) / 5) * 5)
    over_time.plot(t, np.clip(frame, 0, upper), color=BLUE, linewidth=0.6)
    marks = {refresh_ms: f"{args.refresh:g} fps", 1000 / 60: "60 fps target"}
    for ms in marks:
        over_time.axhline(ms, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3)))
    over_time.set(ylim=(0, upper), xlabel="time in session (s)", ylabel="frame time (ms)")
    named = over_time.secondary_yaxis("right")  # the same scale, only naming the two dashed lines
    named.set_yticks(list(marks), labels=list(marks.values()), fontsize=9)
    named.spines["right"].set_visible(False)
    named.tick_params(length=0)
    over_time.set_title(f"Every frame: median {np.median(frame):.2f} ms ({1000 / np.median(frame):.0f} fps), "
                        f"95th percentile {np.percentile(frame, 95):.2f} ms")
    histogram(spread, frame, BLUE, upper)
    spread.set_xlabel("frame time (ms)")
    spread.set_title("How the frame times are spread")
    if args.title:
        fig.suptitle(args.title, x=0.01, ha="left", fontsize=10, color=MUTED)
    fig.savefig(f"{out}_frames.png", dpi=200)
    print(f"Wrote {out}_frames.png")

    if not len(age):
        return
    read = None
    if args.recording:
        rows = [line.split() for line in open(args.recording) if line.strip() and not line.startswith("#")]
        read = np.array([float(row[8]) for row in rows])
        stamps = np.array([float(row[1]) for row in rows])
        print(stats("Motor read (all six servos)", read))
        print(f"Sample rate: {(len(stamps) - 1) / (stamps[-1] - stamps[0]):.1f} per second over "
              f"{stamps[-1] - stamps[0]:.1f} s; longest gap {np.diff(stamps).max() * 1000:.2f} ms")

    # Where the time inside the computer goes: one small panel per stage, same axis.
    stages = ([("Motor read: asking all six servos", read, ORANGE)] if read is not None else []) + [
        ("Sample age when a frame picks it up (includes the read)", age, BLUE),
        ("The program's own work on a frame", work, AQUA),
    ]
    upper = max(12.0, np.ceil(np.percentile(age, 99.5) / 2) * 2)
    fig, axes = plt.subplots(len(stages), 1, figsize=(7.5, 1.9 * len(stages) + 0.5), sharex=True, constrained_layout=True)
    for ax, (name, values, color) in zip(np.atleast_1d(axes), stages):
        histogram(ax, values, color, upper, bins=96)
        ax.set_title(f"{name}: median {np.median(values):.2f} ms, 95th percentile {np.percentile(values, 95):.2f} ms",
                     fontsize=10.5)
    np.atleast_1d(axes)[-1].set_xlabel("milliseconds")
    if args.title:
        fig.suptitle(args.title, x=0.01, ha="left", fontsize=10, color=MUTED)
    fig.savefig(f"{out}_latency.png", dpi=200)
    print(f"Wrote {out}_latency.png")


if __name__ == "__main__":
    main()
