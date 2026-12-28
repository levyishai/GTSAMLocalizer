# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Animates a simulated run from its extract (see extract_run.py): the true pose, GTSAMLocalizer's and another estimator's (and the
wheels' own pose, when the extract has it) on the field, with their position errors over time. When the run learns the field, the learned
tags move on the field too, at their true scale, beside the official layout's.

python render_comparison.py <run.npz> <out.mp4> --title "..." [--view x0 x1 y0 y1] [--speed 3] [--hide-wheels] [--gif <out.gif>]
                           [--preview <time>]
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
    parser.add_argument("--view", type=float, nargs=4, metavar=("X0", "X1", "Y0", "Y1"),
                        help="the part of the field to show, in meters (by default, around the true path)")
    parser.add_argument("--gif", help="also write a short GIF of the first seconds, for a README")
    parser.add_argument("--preview", type=float, help="write only the still at this log time, as a PNG at the output path")
    parser.add_argument("--hide-wheels", action="store_true", help="leave the wheels' own pose out of the drawing (its numbers are still printed)")
    arguments = parser.parse_args()

    run = np.load(arguments.run)
    truth_times, truth = run["truth_times"], run["truth"]
    gtsam_times, gtsam = run["estimate_times"], run["estimate"]
    other_times, other = run["other_times"], run["other"]
    has_wheels = "wheels" in run.files
    shows_wheels = has_wheels and not arguments.hide_wheels
    has_map = "maps" in run.files
    tags = run["tags"]

    # The errors at GTSAMLocalizer's loop times, each pose against the truth interpolated to that moment: a truth sampled more often than
    # once a loop would otherwise be compared with a pose up to a loop old.
    start, end = gtsam_times[0], min(truth_times[-1], gtsam_times[-1], other_times[-1])
    evaluated = gtsam_times[(gtsam_times >= start) & (gtsam_times <= end)]
    true_positions = wpilog.interpolate(truth_times, truth, evaluated)[:, :2]
    gtsam_errors = np.linalg.norm(wpilog.sample(gtsam_times, gtsam, evaluated)[:, :2] - true_positions, axis=1)
    other_errors = np.linalg.norm(wpilog.sample(other_times, other, evaluated)[:, :2] - true_positions, axis=1)
    settled = evaluated >= start + SETTLE_SECONDS
    gtsam_rms = np.sqrt(np.mean(gtsam_errors[settled] ** 2))
    other_rms = np.sqrt(np.mean(other_errors[settled] ** 2))
    print(f"RMS after the first {SETTLE_SECONDS:.0f} s: GTSAMLocalizer {gtsam_rms * 100:.2f} cm (max {gtsam_errors[settled].max() * 100:.1f}), "
          f"{arguments.other_name} {other_rms * 100:.2f} cm (max {other_errors[settled].max() * 100:.1f})")
    if has_wheels:
        wheels_times, wheels = run["wheels_times"], run["wheels"]
        wheels_errors = np.linalg.norm(wpilog.sample(wheels_times, wheels, evaluated)[:, :2] - true_positions, axis=1)
        # The wheels' pose is logged less often than the estimators', so its numbers are taken at its own times, as theirs are.
        own = (wheels_times >= start + SETTLE_SECONDS) & (wheels_times <= end)
        own_errors = np.linalg.norm(wheels[own, :2] - wpilog.interpolate(truth_times, truth, wheels_times[own])[:, :2], axis=1)
        print(f"wheels alone: {np.sqrt(np.mean(own_errors ** 2)) * 100:.2f} cm RMS (max {own_errors.max() * 100:.1f}, "
              f"{own_errors[-1] * 100:.1f} at the end)")

    figure = style.create_figure()
    grid = GridSpec(2, 2, figure=figure, width_ratios=[2.15, 1], height_ratios=[0.11, 1], left=0.05, right=0.98, bottom=0.08, top=0.97,
                    wspace=0.12, hspace=0.05)
    legend = [(style.TRUTH, "truth"), (style.GTSAM, "GTSAMLocalizer"), (style.OTHER, arguments.other_name)]
    if shows_wheels:
        legend.append((style.MUTED, "wheels alone"))
    style.draw_title(figure, arguments.title, legend)

    field = figure.add_subplot(grid[1, 0])
    style.style_field_axes(field)
    # With a view given, the figure keeps that view and the axes' box adjusts; otherwise the limits adjust around the path.
    field.set_aspect("equal", adjustable="box" if arguments.view else "datalim")
    style.draw_field_outline(field)
    if arguments.view:
        field.set_xlim(arguments.view[0], arguments.view[1])
        field.set_ylim(arguments.view[2], arguments.view[3])
    else:
        margin = 1.6
        x_low, x_high = truth[:, 0].min() - margin, truth[:, 0].max() + margin
        y_low, y_high = truth[:, 1].min() - margin, truth[:, 1].max() + margin
        field.set_xlim(max(x_low, -0.5), min(x_high, style.FIELD_LENGTH_METERS + 0.5))
        field.set_ylim(max(y_low, -0.5), min(y_high, style.FIELD_WIDTH_METERS + 0.5))
    tag_yaws = wpilog.yaw_of(tags)
    field.scatter(tags[:, 0], tags[:, 1], marker="s", s=22, color=style.TAG, zorder=2)
    field.quiver(tags[:, 0], tags[:, 1], np.cos(tag_yaws), np.sin(tag_yaws), color=style.TAG, scale=28, width=0.003, zorder=2)

    # The learned map, as it is learned: each tag's learned position, at its true scale, beside where the official layout puts the tag
    # (where the map starts) and where the tag really is (the squares).
    if has_map:
        map_times, map_ids = run["map_times"], run["map_ids"]
        learned = run["maps"][:, :, :3]
        official = run["official_tags"][map_ids - 1, :3] if "official_tags" in run.files else learned[0]
        field.scatter(official[:, 0], official[:, 1], marker="x", s=22, linewidths=1.2, color=style.LAYOUT, zorder=3)
        learned_points = field.scatter([], [], s=14, color=style.GTSAM, zorder=4)
        field.text(0.01, 0.01, "tags: ■ where it really is, x the official layout, ● the learned map", transform=field.transAxes, fontsize=10,
                   color=style.MUTED, zorder=6)

    lines = {}
    poses_to_draw = [("truth", style.TRUTH), ("gtsam", style.GTSAM), ("other", style.OTHER)]
    if shows_wheels:
        poses_to_draw.append(("wheels", style.MUTED))
    for name, color in poses_to_draw:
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
    largest = max(other_errors[settled].max(), wheels_errors[settled].max() if shows_wheels else 0)
    errors.set_ylim(0, max(0.3, min(0.6, largest * 1.1)) * 100)
    errors.set_xlabel("time (s)")
    errors.set_ylabel("position error (cm)")
    if shows_wheels:
        wheels_line, = errors.plot([], [], color=style.MUTED, linewidth=1.2)
    other_line, = errors.plot([], [], color=style.OTHER, linewidth=1.4)
    gtsam_line, = errors.plot([], [], color=style.GTSAM, linewidth=1.6)
    summary = errors.text(0.03, 0.97, "", transform=errors.transAxes, va="top", fontsize=11, color=style.TEXT)

    frame_count = int((end - start) / arguments.speed * 30)

    def draw(frame):
        now = start + frame * arguments.speed / 30
        drawn = [("truth", truth_times, truth), ("gtsam", gtsam_times, gtsam), ("other", other_times, other)]
        if shows_wheels:
            drawn.append(("wheels", wheels_times, wheels))
        for name, times, poses in drawn:
            trail = poses[(times >= now - TRAIL_SECONDS) & (times <= now)]
            lines[name + "_trail"].set_data(trail[:, 0], trail[:, 1])
            pose = wpilog.sample(times, poses, np.array([now]))[0]
            outline = style.robot_outline(pose[0], pose[1], pose[2])
            lines[name + "_robot"].set_data(*outline)
            if name == "truth":
                truth_fill.set_xy(np.column_stack(outline)[:5])
        if has_map:
            index = max(np.searchsorted(map_times, now, side="right") - 1, 0)
            current = learned[index] if now >= map_times[0] else official
            learned_points.set_offsets(current[:, :2])
        shown = evaluated <= now
        gtsam_line.set_data(evaluated[shown] - start, gtsam_errors[shown] * 100)
        other_line.set_data(evaluated[shown] - start, other_errors[shown] * 100)
        if shows_wheels:
            wheels_line.set_data(evaluated[shown] - start, wheels_errors[shown] * 100)
        so_far = shown & settled
        if so_far.any():
            text = (f"RMS so far\nGTSAMLocalizer  {np.sqrt(np.mean(gtsam_errors[so_far] ** 2)) * 100:.1f} cm\n"
                    f"{arguments.other_name}  {np.sqrt(np.mean(other_errors[so_far] ** 2)) * 100:.1f} cm")
            if shows_wheels:
                text += f"\nwheels alone  {np.sqrt(np.mean(wheels_errors[so_far] ** 2)) * 100:.1f} cm"
            summary.set_text(text)
        return list(lines.values()) + [gtsam_line, other_line, summary]

    if arguments.preview is not None:
        draw(int((arguments.preview - start) / arguments.speed * 30))
        figure.savefig(arguments.output, dpi=style.DPI)
        return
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
