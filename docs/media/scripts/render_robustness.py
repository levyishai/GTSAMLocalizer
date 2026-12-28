# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Animates the docs-runs program's robustness run: one frame in ten is a mirrored detection and one in three has a corner 40 px off, the
frame gate rejects them, and the pose stays where the robot is.

python render_robustness.py <run folder> <out.mp4>
"""
import argparse

import numpy as np
from matplotlib.gridspec import GridSpec, GridSpecFromSubplotSpec

import simulation
import style

TRAIL_SECONDS = 2.0
WINDOW_SECONDS = 10.0
SETTLE_SECONDS = 2.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("output")
    parser.add_argument("--speed", type=float, default=2.0, help="run seconds per video second")
    parser.add_argument("--preview", type=float, help="write only the still at this run time, as a PNG at the output path")
    arguments = parser.parse_args()

    run = simulation.Run(arguments.run)
    times = run.times
    settled = times >= SETTLE_SECONDS
    rms = np.sqrt(np.nanmean(run.error[settled] ** 2))
    accepted = run.frames["decision"] == simulation.ACCEPTED
    print(f"{int(run.summary['flipped_frames'])} mirrored and {int(run.summary['outlier_frames'])} outlier-corner frames of "
          f"{len(accepted)}; {np.count_nonzero(~accepted)} rejected; after {SETTLE_SECONDS:.0f} s, error RMS {rms * 100:.2f} cm, "
          f"max {np.nanmax(run.error[settled]) * 100:.2f} cm; reinits {len(run.reinit_times)}")

    figure = style.create_figure()
    style.draw_title(figure, "Rejecting bad detections", [(style.TRUTH, "truth"), (style.GTSAM, "GTSAMLocalizer")])
    figure.text(0.05, 0.855, f"Of {len(accepted)} frames, {int(run.summary['flipped_frames'])} are mirrored detections and "
                f"{int(run.summary['outlier_frames'])} have a corner 40 px off. The gate rejects the frames that disagree, the robust "
                "loss limits the rest,\nand the pose stays within a centimeter.",
                fontsize=12, color=style.TEXT, va="center")
    grid = GridSpec(1, 2, figure=figure, width_ratios=[1.45, 1], left=0.05, right=0.98, bottom=0.14, top=0.8, wspace=0.14)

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

    timeline = GridSpecFromSubplotSpec(2, 1, subplot_spec=grid[0, 1], height_ratios=[1, 0.42], hspace=0.1)
    errors = figure.add_subplot(timeline[0])
    simulation.style_panel(errors)
    errors.set_ylim(0, max(2.0, np.nanmax(run.error[settled]) * 100 * 1.3))
    errors.set_ylabel("position error (cm)")
    errors.tick_params(labelbottom=False)
    error_line, = errors.plot([], [], color=style.GTSAM, linewidth=1.8)
    counts = errors.text(0.03, 0.95, "", transform=errors.transAxes, va="top", fontsize=11, color=style.TEXT)
    frames = figure.add_subplot(timeline[1], sharex=errors)
    simulation.draw_frames(frames, run)
    frames.set_xlabel("time (s)")
    curtain = simulation.create_curtain(frames)
    style.draw_legend(figure, 0.98, 0.035, [(style.GTSAM, "frame accepted"), (style.OTHER, "frame rejected")], fontsize=10, align="right")

    def draw(now):
        shown = times <= now
        index = max(np.searchsorted(times, now, side="right") - 1, 0)
        recent = shown & (times >= now - TRAIL_SECONDS)
        truth_trail.set_data(run.truth[recent, 0], run.truth[recent, 1])
        truth_fill.set_xy(np.column_stack(style.robot_outline(*run.truth[index]))[:5])
        estimate_trail.set_data(run.estimate[recent, 0], run.estimate[recent, 1])
        estimate_robot.set_data(*style.robot_outline(*run.estimate[index]))
        error_line.set_data(times[shown], run.error[shown] * 100)
        errors.set_xlim(max(now, WINDOW_SECONDS) - WINDOW_SECONDS, max(now, WINDOW_SECONDS))
        simulation.set_curtain(curtain, now, times[-1])
        so_far = run.frames["time"] <= now
        counts.set_text(f"frames so far: {np.count_nonzero(so_far & accepted)} accepted, {np.count_nonzero(so_far & ~accepted)} rejected")

    style.save(figure, draw, simulation.frame_times(times[0], times[-1], arguments.speed), arguments.output, arguments.preview)


if __name__ == "__main__":
    main()
