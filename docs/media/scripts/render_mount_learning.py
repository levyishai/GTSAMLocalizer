# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Animates the docs-runs program's mount-learning run: a camera whose configured mount is off, learned while the robot drives, against
the same camera with the configured mount kept.

python render_mount_learning.py <run folder> <out.mp4> [--end 10] [--speed 0.5] [--preview <time>]
"""
import argparse
from pathlib import Path

import numpy as np
from matplotlib.gridspec import GridSpec, GridSpecFromSubplotSpec

import simulation
import style

CAMERA_ID = 0
CONVERGED_METERS = 0.003
GAP_SECONDS = 0.5


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("output")
    parser.add_argument("--end", type=float, default=10.0, help="the run time the animation ends at")
    parser.add_argument("--speed", type=float, default=0.5, help="run seconds per video second")
    parser.add_argument("--preview", type=float, help="write only the still at this run time, as a PNG at the output path")
    arguments = parser.parse_args()

    folder = Path(arguments.run)
    mounts = simulation.read_csv(folder / "mounts.csv")
    estimates = simulation.read_csv(folder / "mount-estimates.csv")
    runs = {name: simulation.Run(folder / name) for name in ["learning", "fixed", "true"]}
    rows = {name: index for index, name in enumerate(mounts["mount"])}
    configured_offset = np.array([mounts[axis][rows["configured"]] - mounts[axis][rows["true"]] for axis in "xyz"])

    times = estimates["time"]
    offsets = np.column_stack([estimates["dx"], estimates["dy"], estimates["dz"]])
    position_error = estimates["translation_error_m"]
    angle_error = np.degrees(estimates["rotation_error_rad"])
    # The 1-sigma radius of each error: the square root of the summed variances, which is the RMS of the error's norm.
    position_sigma = np.sqrt(estimates["sd_x"] ** 2 + estimates["sd_y"] ** 2 + estimates["sd_z"] ** 2)
    angle_sigma = np.degrees(np.sqrt(estimates["sd_roll"] ** 2 + estimates["sd_pitch"] ** 2 + estimates["sd_yaw"] ** 2))

    camera_frames = {}
    for name, run in runs.items():
        own = run.frames["camera"] == CAMERA_ID
        camera_frames[name] = (run.frames["time"][own], run.frames["decision"][own] == simulation.ACCEPTED)
    learning_frame_times = camera_frames["learning"][0]
    gaps = np.flatnonzero(np.diff(learning_frame_times) > GAP_SECONDS)
    gap = (learning_frame_times[gaps[0]], learning_frame_times[gaps[0] + 1]) if len(gaps) else (np.inf, np.inf)
    converged_time = times[np.argmax(position_error < CONVERGED_METERS)]

    def at(time):
        return max(np.searchsorted(times, time, side="right") - 1, 0)

    end = at(arguments.end)
    print(f"configured mount {position_error[0] * 100:.1f} cm and {angle_error[0]:.2f} deg off; at {times[end]:.1f} s "
          f"{position_error[end] * 1000:.1f} mm (1 sigma {position_sigma[end] * 1000:.1f}) and {angle_error[end]:.3f} deg "
          f"(1 sigma {angle_sigma[end]:.3f}); at {times[-1]:.1f} s {position_error[-1] * 1000:.1f} mm (1 sigma "
          f"{position_sigma[-1] * 1000:.1f}) and {angle_error[-1]:.3f} deg (1 sigma {angle_sigma[-1]:.3f})")
    print(f"camera {CAMERA_ID}'s frames: no tag from {gap[0]:.2f} to {gap[1]:.2f} s; position within {CONVERGED_METERS * 1000:.0f} mm "
          f"at {converged_time:.2f} s")
    for name, (frame_times, accepted) in camera_frames.items():
        error = runs[name].error
        print(f"{name}: {accepted.sum()} of {len(accepted)} frames of camera {CAMERA_ID} accepted; pose error RMS "
              f"{np.sqrt(np.nanmean(error ** 2)) * 100:.2f} cm")

    figure = style.create_figure()
    style.draw_title(figure, "Learning a camera's mount while driving", [(style.TRUTH, "true mount"),
                                                                          (style.OTHER, "configured mount"),
                                                                          (style.GTSAM, "learned mount")])
    figure.text(0.05, 0.835, f"Camera {CAMERA_ID}, one of the robot's four cameras, sits {position_error[0] * 100:.1f} cm and "
                f"{angle_error[0]:.1f}° from its configured mount.\nWith its mount estimated, the localizer learns it from the camera's "
                f"frames as the robot drives.", fontsize=12, color=style.TEXT, va="center", linespacing=1.5)
    grid = GridSpec(1, 2, figure=figure, width_ratios=[1, 1.35], left=0.06, right=0.98, bottom=0.12, top=0.74, wspace=0.16)

    # The camera's position relative to the true mount, in the robot's frame, from above and from the side.
    left = GridSpecFromSubplotSpec(2, 1, subplot_spec=grid[0, 0], hspace=0.42)
    span = np.vstack([np.zeros(3), configured_offset]) * 100
    middle = span.mean(axis=0)
    half = (span.max(axis=0) - span.min(axis=0)).max() / 2 + 0.6
    views = []
    for index, (axes_pair, title) in enumerate([((0, 1), "from above (cm)"), ((0, 2), "from the side (cm)")]):
        axes = figure.add_subplot(left[index])
        simulation.style_panel(axes)
        axes.set_aspect("equal")
        first, second = axes_pair
        axes.set_xlim(middle[first] - half, middle[first] + half)
        axes.set_ylim(middle[second] - half * 0.62, middle[second] + half * 0.62)
        axes.set_xlabel("x, forward" if index == 1 else "")
        axes.set_ylabel(["y, left", "z, up"][index])
        axes.set_title(title, fontsize=11, color=style.MUTED, loc="left")
        axes.scatter([0], [0], marker="+", s=260, linewidths=2.4, color=style.TRUTH, zorder=3)
        axes.scatter([configured_offset[first] * 100], [configured_offset[second] * 100], marker="x", s=120, linewidths=2.4, color=style.OTHER,
                     zorder=3)
        trail, = axes.plot([], [], color=style.GTSAM, linewidth=1.4, alpha=0.8, zorder=4)
        point = axes.scatter([], [], s=70, color=style.GTSAM, zorder=5)
        views.append((axes_pair, trail, point))

    right = GridSpecFromSubplotSpec(3, 1, subplot_spec=grid[0, 1], height_ratios=[1, 1, 0.62], hspace=0.5)
    histories = []
    for index, (values, sigma, unit, scale) in enumerate([(position_error, position_sigma, "position error (cm)", 100),
                                                          (angle_error, angle_sigma, "angle error (°)", 1)]):
        axes = figure.add_subplot(right[index])
        simulation.style_panel(axes)
        axes.set_xlim(0, arguments.end)
        axes.set_ylim(0, max(values[0], sigma[0]) * scale * 1.15)
        axes.set_ylabel(unit)
        axes.axhline(values[0] * scale, color=style.OTHER, linewidth=1.2, linestyle=":", zorder=2)
        error_line, = axes.plot([], [], color=style.GTSAM, linewidth=1.8, label="error", zorder=4)
        sigma_line, = axes.plot([], [], color=style.MUTED, linewidth=1.5, linestyle="--", label="1σ", zorder=3)
        readout = axes.text(0.98, 0.9, "", transform=axes.transAxes, ha="right", va="top", fontsize=10, color=style.TEXT)
        if index == 0:
            axes.legend(loc="center right", fontsize=10, labelcolor=style.MUTED)
        histories.append((values * scale, sigma * scale, error_line, sigma_line, readout, " cm" if scale == 100 else "°"))

    frames_axes = figure.add_subplot(right[2])
    simulation.style_panel(frames_axes)
    frames_axes.grid(False)
    frames_axes.set_xlim(0, arguments.end)
    frames_axes.set_ylim(-0.7, 1.7)
    frames_axes.set_yticks([0, 1])
    frames_axes.set_yticklabels(["mount kept", "mount learned"], fontsize=9)
    frames_axes.set_xlabel("time (s)")
    frames_axes.set_title(f"camera {CAMERA_ID}'s frames, accepted in green and rejected in red", fontsize=10, color=style.MUTED, loc="left")
    for row, name in [(1, "learning"), (0, "fixed")]:
        frame_times, accepted = camera_frames[name]
        inside = frame_times < arguments.end - 0.05
        frame_times, accepted = frame_times[inside], accepted[inside]
        frames_axes.scatter(frame_times[accepted], np.full(accepted.sum(), row), marker="|", s=60, linewidths=1.2, color=style.GTSAM)
        frames_axes.scatter(frame_times[~accepted], np.full((~accepted).sum(), row), marker="|", s=60, linewidths=1.2, color=style.OTHER)
    curtain = simulation.create_curtain(frames_axes)
    clock = figure.text(0.98, 0.955, "", fontsize=13, color=style.MUTED, ha="right", va="center")
    caption = figure.text(0.05, 0.035, "", fontsize=12, color=style.TEXT, va="center")

    def describe(now):
        if now < gap[0]:
            return f"Camera {CAMERA_ID} sees tags: its angle is found within its first frames."
        if now < gap[1]:
            return f"Camera {CAMERA_ID} sees no tag: the estimate holds."
        if now < converged_time + 1.5:
            return "Tags in view again: its position is found."
        return "Its uncertainty keeps shrinking. With the configured mount kept, the frame gate rejects every one of its frames."

    def draw(now):
        index = at(now)
        shown = times <= now
        for (first, second), trail, point in views:
            trail.set_data(offsets[shown, first] * 100, offsets[shown, second] * 100)
            point.set_offsets([[offsets[index, first] * 100, offsets[index, second] * 100]])
        for values, sigma, error_line, sigma_line, readout, unit in histories:
            error_line.set_data(times[shown], values[shown])
            sigma_line.set_data(times[shown], sigma[shown])
            digits = 2 if unit == " cm" else 3
            readout.set_text(f"{values[index]:.{digits}f}{unit}, 1σ {sigma[index]:.{digits}f}{unit}")
        simulation.set_curtain(curtain, now, arguments.end)
        clock.set_text(f"{now:4.1f} s")
        caption.set_text(describe(now))

    frame_times = simulation.frame_times(0, arguments.end, arguments.speed)
    style.save(figure, draw, list(frame_times) + [arguments.end] * 60, arguments.output, arguments.preview)


if __name__ == "__main__":
    main()
