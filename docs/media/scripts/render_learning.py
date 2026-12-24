"""Animates the field being learned during a simulated run, from its extract (see extract_run.py): each tag's error against where it
really is, in the official layout and in the learned map, drawn magnified, with the learned map's error over time.

python render_learning.py <run.npz> <out.mp4> --title "..."
"""
import argparse

import numpy as np
from matplotlib.animation import FuncAnimation
from matplotlib.gridspec import GridSpec

import style
import wpilog

MAGNIFICATION = 25
SEEN_SHIFT_METERS = 0.001


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("output")
    parser.add_argument("--title", required=True)
    parser.add_argument("--speed", type=float, default=3.0)
    arguments = parser.parse_args()

    run = np.load(arguments.run)
    map_times = run["map_times"]
    ids = run["map_ids"]
    real = run["tags"][ids - 1, :3]
    official = run["official_tags"][ids - 1, :3]
    truth_times, truth = run["truth_times"], run["truth"]
    learned = run["maps"][:, :, :3]

    seen = np.linalg.norm(learned[-1] - learned[0], axis=1) > SEEN_SHIFT_METERS
    official_rms = np.sqrt(np.mean(np.sum((official[seen] - real[seen]) ** 2, axis=1)))
    learned_rms = np.sqrt(np.mean(np.sum((learned[:, seen] - real[seen]) ** 2, axis=2), axis=1))
    print(f"{seen.sum()} tags seen: official layout {official_rms * 100:.1f} cm RMS, learned map {learned_rms[-1] * 100:.1f} cm at the end")

    figure = style.create_figure()
    grid = GridSpec(1, 2, figure=figure, width_ratios=[2.15, 1], left=0.05, right=0.98, bottom=0.08, top=0.86, wspace=0.12)
    style.draw_title(figure, arguments.title, [(style.TRUTH, "where the tag really is"), (style.LAYOUT, "the official layout's error"),
                                               (style.GTSAM, "the learned map's error")])

    field = figure.add_subplot(grid[0, 0])
    style.style_field_axes(field)
    style.draw_field_outline(field)
    field.set_xlim(-1.5, style.FIELD_LENGTH_METERS + 1.5)
    field.set_ylim(-1.5, style.FIELD_WIDTH_METERS + 1.5)
    field.scatter(real[~seen, 0], real[~seen, 1], marker="s", s=14, color=style.GRID, zorder=2)
    field.scatter(real[seen, 0], real[seen, 1], marker="s", s=22, color=style.TRUTH, zorder=4)
    for index in np.flatnonzero(seen):
        end = real[index] + MAGNIFICATION * (official[index] - real[index])
        field.plot([real[index, 0], end[0]], [real[index, 1], end[1]], color=style.LAYOUT, linewidth=1.6, zorder=3)
    learned_lines = [field.plot([], [], color=style.GTSAM, linewidth=2.2, zorder=5)[0] for _ in np.flatnonzero(seen)]
    robot_fill = field.fill([], [], color=style.TRUTH, alpha=0.3, linewidth=0, zorder=1)[0]
    field.text(0.01, 0.01, f"errors drawn {MAGNIFICATION}× larger", transform=field.transAxes, fontsize=11, color=style.MUTED)

    errors = figure.add_subplot(grid[0, 1])
    errors.set_facecolor(style.PANEL)
    errors.grid(color=style.GRID, linewidth=0.6)
    for spine in errors.spines.values():
        spine.set_visible(False)
    errors.set_xlim(0, map_times[-1] - map_times[0])
    errors.set_ylim(0, official_rms * 100 * 1.3)
    errors.set_xlabel("time (s)")
    errors.set_ylabel(f"error of the {seen.sum()} seen tags, RMS (cm)")
    errors.axhline(official_rms * 100, color=style.LAYOUT, linewidth=1.4, linestyle="--")
    errors.text(0.03, official_rms * 100 * 1.05, "official layout", color=style.MUTED, fontsize=11, transform=errors.get_yaxis_transform())
    learned_curve, = errors.plot([], [], color=style.GTSAM, linewidth=2)
    summary = errors.text(0.97, 0.06, "", transform=errors.transAxes, ha="right", fontsize=12, color=style.TEXT)

    start, end_time = map_times[0], map_times[-1]
    frame_count = int((end_time - start) / arguments.speed * 30) + 2

    def learned_at(now):
        index = np.searchsorted(map_times, now, side="right") - 1
        if index >= len(map_times) - 1:
            return learned[-1]
        fraction = (now - map_times[index]) / (map_times[index + 1] - map_times[index])
        return learned[index] + fraction * (learned[index + 1] - learned[index])

    def draw(frame):
        now = min(start + frame * arguments.speed / 30, end_time)
        current = learned_at(now)
        for line, index in zip(learned_lines, np.flatnonzero(seen)):
            end = real[index] + MAGNIFICATION * (current[index] - real[index])
            line.set_data([real[index, 0], end[0]], [real[index, 1], end[1]])
        pose = wpilog.sample(truth_times, truth, np.array([now]))[0]
        robot_fill.set_xy(np.column_stack(style.robot_outline(pose[0], pose[1], pose[2]))[:5])
        shown = map_times <= now
        learned_curve.set_data(map_times[shown] - start, learned_rms[shown] * 100)
        summary.set_text(f"learned map: {np.sqrt(np.mean(np.sum((current[seen] - real[seen]) ** 2, axis=1))) * 100:.1f} cm")
        return learned_lines + [robot_fill, learned_curve, summary]

    FuncAnimation(figure, draw, frames=frame_count, blit=False).save(arguments.output, writer=style.create_writer())


if __name__ == "__main__":
    main()
