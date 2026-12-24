"""Animates a simulated run from its extract (see extract_run.py): the true pose, GTSAMLocalizer's and another estimator's, on the field,
with their position errors over time.

python render_comparison.py <run.npz> <out.mp4> --title "..." [--gif <out.gif>]
"""
import argparse

import numpy as np
from matplotlib.animation import FuncAnimation
from matplotlib.gridspec import GridSpec

import style
import wpilog

TRAIL_SECONDS = 2.0
SETTLE_SECONDS = 5.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("output")
    parser.add_argument("--title", required=True)
    parser.add_argument("--other-name", default="WPILib's estimator")
    parser.add_argument("--speed", type=float, default=3.0, help="log seconds per video second")
    parser.add_argument("--gif", help="also write a short GIF of the first seconds, for a README")
    arguments = parser.parse_args()

    run = np.load(arguments.run)
    truth_times, truth = run["truth_times"], run["truth"]
    gtsam_times, gtsam = run["estimate_times"], run["estimate"]
    other_times, other = run["other_times"], run["other"]
    tags = run["tags"]

    start, end = gtsam_times[0], min(truth_times[-1], gtsam_times[-1], other_times[-1])
    evaluated = truth_times[(truth_times >= start) & (truth_times <= end)]
    gtsam_errors = np.linalg.norm(wpilog.sample(gtsam_times, gtsam, evaluated)[:, :2] - wpilog.sample(truth_times, truth, evaluated)[:, :2], axis=1)
    other_errors = np.linalg.norm(wpilog.sample(other_times, other, evaluated)[:, :2] - wpilog.sample(truth_times, truth, evaluated)[:, :2], axis=1)
    settled = evaluated >= start + SETTLE_SECONDS
    gtsam_rms = np.sqrt(np.mean(gtsam_errors[settled] ** 2))
    other_rms = np.sqrt(np.mean(other_errors[settled] ** 2))
    print(f"RMS after the first {SETTLE_SECONDS:.0f} s: GTSAMLocalizer {gtsam_rms * 100:.2f} cm (max {gtsam_errors[settled].max() * 100:.1f}), "
          f"{arguments.other_name} {other_rms * 100:.2f} cm (max {other_errors[settled].max() * 100:.1f})")

    figure = style.create_figure()
    grid = GridSpec(2, 2, figure=figure, width_ratios=[2.15, 1], height_ratios=[0.11, 1], left=0.05, right=0.98, bottom=0.08, top=0.97,
                    wspace=0.12, hspace=0.05)
    style.draw_title(figure, arguments.title, [(style.TRUTH, "truth"), (style.GTSAM, "GTSAMLocalizer"), (style.OTHER, arguments.other_name)])

    field = figure.add_subplot(grid[1, 0])
    style.style_field_axes(field)
    field.set_aspect("equal", adjustable="datalim")
    style.draw_field_outline(field)
    margin = 1.6
    x_low, x_high = truth[:, 0].min() - margin, truth[:, 0].max() + margin
    y_low, y_high = truth[:, 1].min() - margin, truth[:, 1].max() + margin
    field.set_xlim(max(x_low, -0.5), min(x_high, style.FIELD_LENGTH_METERS + 0.5))
    field.set_ylim(max(y_low, -0.5), min(y_high, style.FIELD_WIDTH_METERS + 0.5))
    tag_yaws = wpilog.yaw_of(tags)
    field.scatter(tags[:, 0], tags[:, 1], marker="s", s=22, color=style.TAG, zorder=2)
    field.quiver(tags[:, 0], tags[:, 1], np.cos(tag_yaws), np.sin(tag_yaws), color=style.TAG, scale=28, width=0.003, zorder=2)

    lines = {}
    for name, color in [("truth", style.TRUTH), ("gtsam", style.GTSAM), ("other", style.OTHER)]:
        lines[name + "_trail"], = field.plot([], [], color=color, linewidth=2.2, alpha=0.9, zorder=3)
        lines[name + "_robot"], = field.plot([], [], color=color, linewidth=2.0, zorder=4)
    # The truth as a filled robot underneath, so an estimate on top of it reads as on top.
    truth_fill = field.fill([], [], color=style.TRUTH, alpha=0.35, zorder=2.5, linewidth=0)[0]

    errors = figure.add_subplot(grid[1, 1])
    errors.set_facecolor(style.PANEL)
    errors.grid(color=style.GRID, linewidth=0.6)
    for spine in errors.spines.values():
        spine.set_visible(False)
    errors.set_xlim(0, end - start)
    errors.set_ylim(0, max(0.3, min(0.6, other_errors[settled].max() * 1.1)) * 100)
    errors.set_xlabel("time (s)")
    errors.set_ylabel("position error (cm)")
    other_line, = errors.plot([], [], color=style.OTHER, linewidth=1.4)
    gtsam_line, = errors.plot([], [], color=style.GTSAM, linewidth=1.6)
    summary = errors.text(0.03, 0.97, "", transform=errors.transAxes, va="top", fontsize=11, color=style.TEXT)

    frame_count = int((end - start) / arguments.speed * 30)

    def draw(frame):
        now = start + frame * arguments.speed / 30
        for name, times, poses in [("truth", truth_times, truth), ("gtsam", gtsam_times, gtsam), ("other", other_times, other)]:
            trail = poses[(times >= now - TRAIL_SECONDS) & (times <= now)]
            lines[name + "_trail"].set_data(trail[:, 0], trail[:, 1])
            pose = wpilog.sample(times, poses, np.array([now]))[0]
            outline = style.robot_outline(pose[0], pose[1], pose[2])
            lines[name + "_robot"].set_data(*outline)
            if name == "truth":
                truth_fill.set_xy(np.column_stack(outline)[:5])
        shown = evaluated <= now
        gtsam_line.set_data(evaluated[shown] - start, gtsam_errors[shown] * 100)
        other_line.set_data(evaluated[shown] - start, other_errors[shown] * 100)
        so_far = shown & settled
        if so_far.any():
            summary.set_text(f"RMS so far\nGTSAMLocalizer  {np.sqrt(np.mean(gtsam_errors[so_far] ** 2)) * 100:.1f} cm\n"
                             f"{arguments.other_name}  {np.sqrt(np.mean(other_errors[so_far] ** 2)) * 100:.1f} cm")
        return list(lines.values()) + [gtsam_line, other_line, summary]

    animation = FuncAnimation(figure, draw, frames=frame_count, blit=False)
    animation.save(arguments.output, writer=style.create_writer())
    if arguments.gif:
        # The first 36 s at 10 frames a second, at three quarters of the video's size: the whole figure scaled, so nothing overlaps.
        gif_frames = min(frame_count, 12 * 30)
        from matplotlib.animation import PillowWriter
        FuncAnimation(figure, draw, frames=range(0, gif_frames, 3), blit=False).save(arguments.gif, writer=PillowWriter(fps=10),
                                                                                    dpi=style.DPI * 0.75)


if __name__ == "__main__":
    main()
