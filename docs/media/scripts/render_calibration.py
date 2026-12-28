# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Animates the docs-runs program's calibration run: a camera whose configured mount is off, its detected tag corners against the corners the
localizer predicts with the configured mount and with the mount gtsamcalibrator found, frame by frame.

python render_calibration.py <run folder> <out.mp4>
"""
import argparse
from pathlib import Path

import numpy as np
from matplotlib.gridspec import GridSpec, GridSpecFromSubplotSpec

import simulation
import style

CLOSE_UP_HALF_WIDTH_PIXELS = 70


def quad(corners):
    """The 4 corners {x0, y0, ..., x3, y3} as a closed outline."""
    points = corners.reshape(4, 2)
    return np.vstack([points, points[:1]])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("output")
    parser.add_argument("--preview", type=float, help="write only the still of the first frame at this run time, as a PNG at the output path")
    arguments = parser.parse_args()

    folder = Path(arguments.run)
    corners = simulation.read_csv(folder / "corners.csv")
    errors = simulation.read_csv(folder / "errors.csv")
    summary = simulation.read_csv(folder / "summary.csv")
    camera = {name: values[0] for name, values in simulation.read_csv(folder / "camera.csv").items()}
    times = corners["time"]
    detected = np.column_stack([corners[f"c{index}"] for index in range(8)])
    predicted, rms = {}, {}
    for mount in ["configured", "calibrated"]:
        rows = errors["mount"] == mount
        by_time = {time: index for index, time in enumerate(errors["time"][rows])}
        values = np.column_stack([errors[f"e{index}"][rows] for index in range(8)])
        order = np.array([by_time[time] for time in times])
        predicted[mount] = detected + values[order]
        rms[mount] = np.sqrt(np.mean(values[order] ** 2, axis=1))
    mount_error = {mount: (summary["translation_error_m"][index], np.degrees(summary["rotation_error_rad"][index]))
                   for index, mount in enumerate(summary["mount"])}
    total_rms = {mount: np.sqrt(np.mean(rms[mount] ** 2)) for mount in rms}
    print(f"{len(times)} frames; configured mount {mount_error['configured'][0] * 100:.1f} cm and {mount_error['configured'][1]:.2f} deg "
          f"off, {total_rms['configured']:.1f} px RMS; calibrated {mount_error['calibrated'][0] * 1000:.1f} mm and "
          f"{mount_error['calibrated'][1]:.3f} deg off, {total_rms['calibrated']:.2f} px RMS")

    figure = style.create_figure()
    style.draw_title(figure, "Calibrating a camera's mount", [(style.TRUTH, "detected corners"),
                                                              (style.OTHER, "predicted with the configured mount"),
                                                              (style.GTSAM, "predicted after calibration")])
    figure.text(0.05, 0.855, f"The camera sits {mount_error['configured'][0] * 100:.1f} cm and {mount_error['configured'][1]:.1f}° from "
                f"where the robot code says. gtsamcalibrator finds it to {mount_error['calibrated'][0] * 1000:.0f} mm and "
                f"{mount_error['calibrated'][1]:.2f}°.", fontsize=12, color=style.TEXT, va="center")
    grid = GridSpec(1, 2, figure=figure, width_ratios=[1.45, 1], left=0.05, right=0.98, bottom=0.09, top=0.8, wspace=0.14)

    image = figure.add_subplot(grid[0, 0])
    simulation.style_panel(image)
    image.set_aspect("equal")
    image.set_xlim(0, camera["width_px"])
    image.set_ylim(camera["height_px"], 0)
    image.set_xlabel("x (px)")
    image.set_ylabel("y (px)")
    image.set_title("the camera's image", fontsize=11, color=style.MUTED, loc="left")

    right = GridSpecFromSubplotSpec(2, 1, subplot_spec=grid[0, 1], height_ratios=[1.1, 1], hspace=0.32)
    close_up = figure.add_subplot(right[0])
    simulation.style_panel(close_up)
    close_up.set_aspect("equal")
    close_up.set_xticks([])
    close_up.set_yticks([])
    close_up.set_title("close-up of the tag", fontsize=11, color=style.MUTED, loc="left")

    outlines = {}
    for axes, width in [(image, 1.6), (close_up, 2.2)]:
        outlines[axes] = {
            "detected": axes.fill([], [], color=style.TRUTH, alpha=0.3, linewidth=width, edgecolor=style.TRUTH, zorder=3)[0],
            "configured": axes.plot([], [], color=style.OTHER, linewidth=width, zorder=4)[0],
            "calibrated": axes.plot([], [], color=style.GTSAM, linewidth=width, zorder=5)[0],
        }
    scale_bar, = close_up.plot([], [], color=style.TEXT, linewidth=2, zorder=6)
    scale_text = close_up.text(0, 0, "20 px", color=style.TEXT, fontsize=10, ha="center", va="bottom", zorder=6)

    history = figure.add_subplot(right[1])
    simulation.style_panel(history)
    history.set_yscale("log")
    history.set_xlim(-2, len(times) + 2)
    history.set_ylim(0.1, 100)
    history.set_xlabel("frame")
    history.set_ylabel("corner error, RMS (px)")
    configured_points = history.scatter([], [], s=10, color=style.OTHER, zorder=3)
    calibrated_points = history.scatter([], [], s=10, color=style.GTSAM, zorder=4)
    totals = history.text(0.97, 0.95, "", transform=history.transAxes, ha="right", va="top", fontsize=10, color=style.TEXT)
    frame_numbers = np.arange(len(times))

    # One video frame per camera frame that saw the tag: the tag is in view in bursts, so stepping by time would mostly show none.
    def draw(index):
        index = int(index)
        for axes, artists in outlines.items():
            artists["detected"].set_xy(quad(detected[index]))
            for mount in ["configured", "calibrated"]:
                outline = quad(predicted[mount][index])
                artists[mount].set_data(outline[:, 0], outline[:, 1])
        points = np.vstack([detected[index].reshape(4, 2)] + [predicted[mount][index].reshape(4, 2) for mount in predicted])
        center = (points.min(axis=0) + points.max(axis=0)) / 2
        extent = points.max(axis=0) - points.min(axis=0)
        half = max(max(extent[0], extent[1] / 0.62) / 2 * 1.2, CLOSE_UP_HALF_WIDTH_PIXELS)
        close_up.set_xlim(center[0] - half, center[0] + half)
        close_up.set_ylim(center[1] + half * 0.62, center[1] - half * 0.62)
        bar_start = center + np.array([half * 0.95 - 20, half * 0.62 * 0.9])
        scale_bar.set_data([bar_start[0], bar_start[0] + 20], [bar_start[1], bar_start[1]])
        scale_text.set_position((bar_start[0] + 10, bar_start[1] - half * 0.03))
        shown = frame_numbers <= index
        configured_points.set_offsets(np.column_stack([frame_numbers[shown], rms["configured"][shown]]))
        calibrated_points.set_offsets(np.column_stack([frame_numbers[shown], rms["calibrated"][shown]]))
        totals.set_text(f"configured mount: {np.sqrt(np.mean(rms['configured'][shown] ** 2)):.1f} px\n"
                        f"after calibration: {np.sqrt(np.mean(rms['calibrated'][shown] ** 2)):.2f} px")

    preview = None if arguments.preview is None else np.searchsorted(times, arguments.preview)
    style.save(figure, draw, list(frame_numbers) + [frame_numbers[-1]] * 15, arguments.output, preview, fps=15)


if __name__ == "__main__":
    main()
