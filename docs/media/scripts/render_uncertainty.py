# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Animates the docs-runs program's uncertainty run: no camera delivers frames for a while, the pose rides on odometry and its uncertainty
grows, and the first frames after it bring both back. A close-up follows the robot with the 95% ellipse of the position.

python render_uncertainty.py <run folder> <out.mp4>
"""
import argparse

import numpy as np
from matplotlib.gridspec import GridSpec, GridSpecFromSubplotSpec
from matplotlib.patches import Ellipse

import simulation
import style

TRAIL_SECONDS = 2.0
# The 95% quantile of the chi-square distribution with 2 degrees of freedom: the 95% ellipse is this many standard deviations across.
ELLIPSE_SCALE = np.sqrt(5.991)
CLOSE_UP_HALF_WIDTH_METERS = 0.3


def ellipse_of(covariance):
    """The 95% ellipse of a 2 by 2 covariance, as (width, height, angle in degrees)."""
    values, vectors = np.linalg.eigh(covariance)
    values = np.clip(values, 0, None)
    angle = np.degrees(np.arctan2(vectors[1, 1], vectors[0, 1]))
    return 2 * ELLIPSE_SCALE * np.sqrt(values[1]), 2 * ELLIPSE_SCALE * np.sqrt(values[0]), angle


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("output")
    parser.add_argument("--speed", type=float, default=1.5, help="run seconds per video second")
    parser.add_argument("--preview", type=float, help="write only the still at this run time, as a PNG at the output path")
    arguments = parser.parse_args()

    run = simulation.Run(arguments.run)
    times = run.times
    frame_times = np.sort(run.frames["time"])
    gaps = np.diff(frame_times)
    blackout_start, blackout_end = frame_times[np.argmax(gaps)], frame_times[np.argmax(gaps) + 1]
    standard_deviation = np.sqrt(np.clip((run.covariance[:, 0, 0] + run.covariance[:, 1, 1]) / 2, 0, None))
    inside = np.array([np.linalg.norm(np.linalg.solve(np.linalg.cholesky(covariance), error)) <= ELLIPSE_SCALE
                       if np.all(np.isfinite(covariance)) else False
                       for covariance, error in zip(run.covariance, run.estimate[:, :2] - run.truth[:, :2])])
    print(f"no frames from {blackout_start:.2f} to {blackout_end:.2f} s; largest error {np.nanmax(run.error) * 100:.1f} cm, largest "
          f"standard deviation {np.nanmax(standard_deviation) * 100:.1f} cm; truth inside the 95% ellipse in {inside.mean() * 100:.0f}% "
          f"of cycles")

    figure = style.create_figure()
    style.draw_title(figure, "How sure the pose is", [(style.TRUTH, "truth"), (style.GTSAM, "GTSAMLocalizer, with its 95% ellipse")])
    caption = figure.text(0.05, 0.855, "", fontsize=12, color=style.TEXT, va="center")
    grid = GridSpec(1, 2, figure=figure, width_ratios=[1.45, 1], left=0.05, right=0.98, bottom=0.09, top=0.8, wspace=0.14)

    field = figure.add_subplot(grid[0, 0])
    style.style_field_axes(field)
    field.set_aspect("equal", adjustable="datalim")
    style.draw_field_outline(field)
    x_limits, y_limits = simulation.field_limits(run.truth, 1.2, run.summary["field_length_m"], run.summary["field_width_m"])
    field.set_xlim(*x_limits)
    field.set_ylim(*y_limits)
    simulation.draw_tags(field, run)
    truth_fill = field.fill([], [], color=style.TRUTH, alpha=0.35, zorder=2.5, linewidth=0)[0]
    truth_trail, = field.plot([], [], color=style.TRUTH, linewidth=2.2, zorder=3)
    estimate_trail, = field.plot([], [], color=style.GTSAM, linewidth=2.2, zorder=3)
    estimate_robot, = field.plot([], [], color=style.GTSAM, linewidth=2.0, zorder=4)

    right = GridSpecFromSubplotSpec(2, 1, subplot_spec=grid[0, 1], height_ratios=[1.15, 1], hspace=0.32)
    close_up = figure.add_subplot(right[0])
    simulation.style_panel(close_up)
    close_up.set_aspect("equal")
    close_up.set_xticks([])
    close_up.set_yticks([])
    close_up.set_title("close-up, following the robot", fontsize=11, color=style.MUTED, loc="left")
    ellipse = Ellipse((0, 0), 0, 0, facecolor=style.GTSAM, alpha=0.25, edgecolor=style.GTSAM, linewidth=1.5, zorder=3)
    close_up.add_patch(ellipse)
    truth_point = close_up.scatter([], [], s=60, color=style.TRUTH, zorder=4)
    estimate_point = close_up.scatter([], [], s=60, color=style.GTSAM, zorder=5)
    scale_bar, = close_up.plot([], [], color=style.TEXT, linewidth=2, zorder=6)
    scale_text = close_up.text(0, 0, "10 cm", color=style.TEXT, fontsize=10, ha="center", va="bottom", zorder=6)

    history = figure.add_subplot(right[1])
    simulation.style_panel(history)
    history.set_xlim(0, times[-1])
    history.set_ylim(0, np.nanmax(np.concatenate([run.error, standard_deviation])) * 100 * 1.15)
    history.set_xlabel("time (s)")
    history.set_ylabel("cm")
    history.axvspan(blackout_start, blackout_end, color=style.WARNING, alpha=0.12, linewidth=0)
    history.text((blackout_start + blackout_end) / 2, history.get_ylim()[1] * 0.92, "no frames", color=style.WARNING, fontsize=10,
                 ha="center")
    error_line, = history.plot([], [], color=style.GTSAM, linewidth=1.8, label="position error")
    deviation_line, = history.plot([], [], color=style.MUTED, linewidth=1.6, linestyle="--", label="standard deviation")
    history.legend(loc="upper left", fontsize=10, labelcolor=style.MUTED)

    def describe(now):
        if now < blackout_start:
            return "Frames arrive: the pose is sure to a few millimeters."
        if now < blackout_end:
            return "No camera sees a tag: the pose rides on odometry alone, and its uncertainty grows with every meter driven."
        return "Frames are back: the first one pulls the pose in, and the uncertainty collapses."

    def draw(now):
        shown = times <= now
        index = max(np.searchsorted(times, now, side="right") - 1, 0)
        recent = shown & (times >= now - TRAIL_SECONDS)
        truth_trail.set_data(run.truth[recent, 0], run.truth[recent, 1])
        truth_fill.set_xy(np.column_stack(style.robot_outline(*run.truth[index]))[:5])
        estimate_trail.set_data(run.estimate[recent, 0], run.estimate[recent, 1])
        estimate_robot.set_data(*style.robot_outline(*run.estimate[index]))
        center = run.truth[index, :2]
        half = CLOSE_UP_HALF_WIDTH_METERS
        close_up.set_xlim(center[0] - half, center[0] + half)
        close_up.set_ylim(center[1] - half * 0.62, center[1] + half * 0.62)
        truth_point.set_offsets([center])
        estimate_point.set_offsets([run.estimate[index, :2]])
        if np.all(np.isfinite(run.covariance[index])):
            width, height, angle = ellipse_of(run.covariance[index])
            ellipse.set_center(run.estimate[index, :2])
            ellipse.width, ellipse.height, ellipse.angle = width, height, angle
        bar_start = center + np.array([half - 0.14, -half * 0.62 + 0.03])
        scale_bar.set_data([bar_start[0], bar_start[0] + 0.1], [bar_start[1], bar_start[1]])
        scale_text.set_position((bar_start[0] + 0.05, bar_start[1] + 0.01))
        error_line.set_data(times[shown], run.error[shown] * 100)
        deviation_line.set_data(times[shown], standard_deviation[shown] * 100)
        caption.set_text(describe(now))

    style.save(figure, draw, simulation.frame_times(times[0], times[-1], arguments.speed), arguments.output, arguments.preview)


if __name__ == "__main__":
    main()
