"""Animates the field being learned during a simulated run, from its extract (see extract_run.py): each tag's error against where it
really is, in the official layout and in the learned map, drawn magnified on the field; close-ups of the six tags the official layout
puts farthest from where they are, with each learned position moving there; and the learned map's error over time.

python render_learning.py <run.npz> <out.mp4> --title "..." [--speed 3] [--preview <time>]
"""
import argparse

import numpy as np
from matplotlib.animation import FuncAnimation
from matplotlib.gridspec import GridSpec, GridSpecFromSubplotSpec

import style
import wpilog

MAGNIFICATION = 25
SEEN_SHIFT_METERS = 0.001
CLOSE_UP_COUNT = 6


def style_panel(axes):
    axes.set_facecolor(style.PANEL)
    axes.grid(color=style.GRID, linewidth=0.6)
    axes.tick_params(length=0, labelsize=9)
    for spine in axes.spines.values():
        spine.set_visible(False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("output")
    parser.add_argument("--title", required=True)
    parser.add_argument("--speed", type=float, default=3.0)
    parser.add_argument("--preview", type=float, help="write only the still at this run time, as a PNG at the output path")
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
    # The close-ups: the seen tags whose official pose is farthest, on the field's floor, from where they really are.
    planar_official_error = np.linalg.norm((official - real)[:, :2], axis=1)
    close_ups = [index for index in np.argsort(-planar_official_error) if seen[index]][:CLOSE_UP_COUNT]
    for index in close_ups:
        print(f"tag {ids[index]}: official {planar_official_error[index] * 100:.1f} cm, learned "
              f"{np.linalg.norm((learned[-1] - real)[index, :2]) * 100:.1f} cm at the end, from above")

    figure = style.create_figure()
    grid = GridSpec(1, 2, figure=figure, width_ratios=[1.55, 1], left=0.05, right=0.985, bottom=0.08, top=0.86, wspace=0.1)
    style.draw_title(figure, arguments.title, [(style.TRUTH, "where the tag really is"), (style.LAYOUT, "the official layout"),
                                               (style.GTSAM, "the learned map")])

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
    for index in close_ups:
        field.annotate(str(ids[index]), real[index, :2], xytext=(5, 5), textcoords="offset points", fontsize=10, color=style.TEXT, zorder=6)
    learned_lines = [field.plot([], [], color=style.GTSAM, linewidth=2.2, zorder=5)[0] for _ in np.flatnonzero(seen)]
    robot_fill = field.fill([], [], color=style.TRUTH, alpha=0.3, linewidth=0, zorder=1)[0]
    field.text(0.01, 0.01, f"errors drawn {MAGNIFICATION}× larger", transform=field.transAxes, fontsize=11, color=style.MUTED)

    right = GridSpecFromSubplotSpec(3, 3, subplot_spec=grid[0, 1], height_ratios=[1, 1, 0.95], hspace=0.55, wspace=0.28)
    panels = []
    for slot, index in enumerate(close_ups):
        axes = figure.add_subplot(right[slot // 3, slot % 3])
        style_panel(axes)
        axes.set_aspect("equal")
        offsets = np.vstack([np.zeros(2), (official - real)[index, :2], (learned[:, index] - real[index])[:, :2]]) * 100
        middle = (offsets.min(axis=0) + offsets.max(axis=0)) / 2
        half = (offsets.max(axis=0) - offsets.min(axis=0)).max() / 2 + 1.5
        axes.set_xlim(middle[0] - half, middle[0] + half)
        axes.set_ylim(middle[1] - half, middle[1] + half)
        axes.set_title(f"tag {ids[index]} (cm)", fontsize=10, color=style.MUTED, loc="left", pad=3)
        axes.scatter([0], [0], marker="s", s=60, color=style.TRUTH, zorder=3)
        axes.scatter([offsets[1, 0]], [offsets[1, 1]], marker="x", s=60, linewidths=2, color=style.LAYOUT, zorder=3)
        trail, = axes.plot([], [], color=style.GTSAM, linewidth=1.4, alpha=0.8, zorder=4)
        point = axes.scatter([], [], s=40, color=style.GTSAM, zorder=5)
        readout = axes.text(0.97, 0.04, "", transform=axes.transAxes, ha="right", va="bottom", fontsize=9, color=style.TEXT, zorder=6)
        panels.append((index, trail, point, readout))

    errors = figure.add_subplot(right[2, :])
    style_panel(errors)
    errors.set_xlim(0, map_times[-1] - map_times[0])
    errors.set_ylim(0, official_rms * 100 * 1.3)
    errors.set_xlabel("time (s)", fontsize=10)
    errors.set_ylabel(f"{seen.sum()} seen tags,\nRMS (cm)", fontsize=10)
    errors.axhline(official_rms * 100, color=style.LAYOUT, linewidth=1.4, linestyle="--")
    errors.text(0.03, official_rms * 100 * 1.06, "official layout", color=style.MUTED, fontsize=10, transform=errors.get_yaxis_transform())
    learned_curve, = errors.plot([], [], color=style.GTSAM, linewidth=2)
    summary = errors.text(0.97, 0.08, "", transform=errors.transAxes, ha="right", fontsize=11, color=style.TEXT)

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
        for index, trail, point, readout in panels:
            # The trail starts at the official pose, the prior the learned map starts from, and runs through every logged map.
            path = np.vstack([official[index][None, :], learned[shown, index], current[index][None, :]])[:, :2] - real[index, :2]
            trail.set_data(path[:, 0] * 100, path[:, 1] * 100)
            point.set_offsets([path[-1] * 100])
            readout.set_text(f"{np.linalg.norm(path[-1]) * 100:.1f} cm off")
        learned_curve.set_data(map_times[shown] - start, learned_rms[shown] * 100)
        summary.set_text(f"learned map: {np.sqrt(np.mean(np.sum((current[seen] - real[seen]) ** 2, axis=1))) * 100:.1f} cm")
        return learned_lines + [robot_fill, learned_curve, summary]

    if arguments.preview is not None:
        draw(int((arguments.preview - start) / arguments.speed * 30))
        figure.savefig(arguments.output, dpi=style.DPI)
        return
    FuncAnimation(figure, draw, frames=list(range(frame_count)) + [frame_count - 1] * 60, blit=False).save(arguments.output,
                                                                                                        writer=style.create_writer())


if __name__ == "__main__":
    main()
