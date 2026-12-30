"""Animates the docs-runs program's recovery run: a robot that starts without a reset finds itself from the pose candidates; then a collision
moves it, its frames contradict the pose and are rejected, and about half a second later the candidates bring the estimate back. The video
slows down around the collision, which is over too fast to see otherwise.

python render_recovery.py <run folder> <out.mp4>
"""
import argparse

import numpy as np
from matplotlib.gridspec import GridSpec, GridSpecFromSubplotSpec

import simulation
import style

TRAIL_SECONDS = 2.0
SLOW_SPEED = 0.25
CANDIDATE_SECONDS = 0.3


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("output")
    parser.add_argument("--speed", type=float, default=2.0, help="run seconds per video second")
    parser.add_argument("--preview", type=float, help="write only the still at this run time, as a PNG at the output path")
    arguments = parser.parse_args()

    run = simulation.Run(arguments.run)
    times = run.times
    true_steps = np.hypot(*np.diff(run.truth[:, :2], axis=0).T)
    shift_index = int(np.argmax(true_steps)) + 1
    shift_time = times[shift_index]
    shift_meters = np.nanmax(run.error[shift_index:shift_index + 5])
    first_pose_time = times[np.argmax(run.has_pose)]
    recovery_time = run.reinit_times[run.reinit_times > shift_time].min()
    after = times >= recovery_time + 1
    print(f"first pose {first_pose_time:.2f} s; collision at {shift_time:.2f} s moved the robot {shift_meters * 100:.0f} cm; "
          f"recovered at {recovery_time:.2f} s; after it, error RMS {np.sqrt(np.nanmean(run.error[after] ** 2)) * 100:.2f} cm")

    figure = style.create_figure()
    style.draw_title(figure, "Recovering from a collision", [(style.TRUTH, "truth"), (style.GTSAM, "GTSAMLocalizer"),
                                                              (style.MUTED, "pose candidates")])
    caption = figure.text(0.05, 0.855, "", fontsize=12, color=style.TEXT, va="center")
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
    truth_robot, = field.plot([], [], color=style.TRUTH, linewidth=2.0, zorder=4)
    estimate_trail, = field.plot([], [], color=style.GTSAM, linewidth=2.2, zorder=3)
    estimate_robot, = field.plot([], [], color=style.GTSAM, linewidth=2.0, zorder=4)
    candidate_points = field.scatter([], [], marker="x", s=30, linewidths=1.4, color=style.MUTED, zorder=5)

    timeline = GridSpecFromSubplotSpec(3, 1, subplot_spec=grid[0, 1], height_ratios=[1, 0.09, 0.32], hspace=0.12)
    errors = figure.add_subplot(timeline[0])
    simulation.style_panel(errors)
    errors.set_xlim(0, times[-1])
    errors.set_ylim(0, np.nanmax(run.error) * 100 * 1.15)
    errors.set_ylabel("position error (cm)")
    errors.tick_params(labelbottom=False)
    for time, label, offset, alignment in [(shift_time, "collision", -0.2, "right"), (recovery_time, "recovered", 0.2, "left")]:
        errors.axvline(time, color=style.MUTED, linewidth=1, linestyle="--")
        errors.text(time + offset, np.nanmax(run.error) * 100 * 1.07, label, color=style.MUTED, fontsize=10, ha=alignment)
    error_line, = errors.plot([], [], color=style.GTSAM, linewidth=1.8)

    health = figure.add_subplot(timeline[1], sharex=errors)
    simulation.draw_health(health, run)
    health.tick_params(labelbottom=False)
    frames = figure.add_subplot(timeline[2], sharex=errors)
    simulation.draw_frames(frames, run)
    frames.set_xlabel("time (s)")
    curtains = [simulation.create_curtain(axes) for axes in (health, frames)]
    style.draw_legend(figure, 0.98, 0.035, [(simulation.HEALTH_COLORS[0], "OK"), (simulation.HEALTH_COLORS[1], "DEGRADED"),
                                            (simulation.HEALTH_COLORS[2], "LOST"), (style.GTSAM, "frame accepted"),
                                            (style.OTHER, "frame rejected")], fontsize=10, align="right")

    def describe(now):
        if now < first_pose_time + 2.5:
            return "Started without a reset: the first pose came from the cameras' pose candidates."
        if now < shift_time:
            return "Tracking: every frame is accepted."
        if now < recovery_time:
            return (f"A collision moved the robot {shift_meters * 100:.0f} cm. Its frames contradict the pose, so the gate rejects them "
                    "(slowed down).")
        return (f"After {recovery_time - shift_time:.1f} s of that, the pose candidates rebuilt the estimate, and the inputs since were "
                "replayed.")

    def draw(now):
        shown = times <= now
        index = max(np.searchsorted(times, now, side="right") - 1, 0)
        recent = shown & (times >= now - TRAIL_SECONDS)
        truth_trail.set_data(run.truth[recent, 0], run.truth[recent, 1])
        outline = style.robot_outline(*run.truth[index])
        truth_robot.set_data(*outline)
        truth_fill.set_xy(np.column_stack(outline)[:5])
        posed = recent & run.has_pose
        estimate_trail.set_data(run.estimate[posed, 0], run.estimate[posed, 1])
        if run.has_pose[index]:
            estimate_robot.set_data(*style.robot_outline(*run.estimate[index]))
        else:
            estimate_robot.set_data([], [])
        candidates = (run.candidates["time"] <= now) & (run.candidates["time"] > now - CANDIDATE_SECONDS)
        candidate_points.set_offsets(np.column_stack([run.candidates["x"][candidates], run.candidates["y"][candidates]]))
        error_line.set_data(times[shown], run.error[shown] * 100)
        for curtain in curtains:
            simulation.set_curtain(curtain, now, times[-1])
        caption.set_text(describe(now))

    slow_start, slow_end = shift_time - 0.1, recovery_time + 0.4
    frame_times = np.concatenate([simulation.frame_times(times[0], slow_start, arguments.speed),
                                  simulation.frame_times(slow_start, slow_end, SLOW_SPEED),
                                  simulation.frame_times(slow_end, times[-1], arguments.speed)])
    style.save(figure, draw, frame_times, arguments.output, arguments.preview)


if __name__ == "__main__":
    main()
