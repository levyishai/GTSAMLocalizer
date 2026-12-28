# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Reads the CSV files the docs-runs program writes (tools/docs/DocsRuns.cpp), and draws what its animations share: a run's
health, its frame decisions, and the curtain that hides what has not happened yet.
"""
from pathlib import Path

import numpy as np
from matplotlib.patches import Rectangle

import style

HEALTH_COLORS = {0: style.GOOD, 1: style.WARNING, 2: style.OTHER}
HEALTH_NAMES = {0: "OK", 1: "DEGRADED", 2: "LOST"}
ACCEPTED = 0


def _parse(value):
    try:
        return float(value)
    except ValueError:
        if "nan" in value.lower():
            return float("nan")
        raise


def read_csv(path):
    """Returns a dict from column name to a numpy array: numbers when every value is one, strings otherwise."""
    with open(path, encoding="utf-8") as file:
        header = file.readline().strip().split(",")
        rows = [line.strip().split(",") for line in file if line.strip()]
    columns = {}
    for index, name in enumerate(header):
        values = [row[index] for row in rows]
        try:
            columns[name] = np.array([_parse(value) for value in values], dtype=float)
        except ValueError:
            columns[name] = np.array(values)
    return columns


class Run:
    """One exported run: its tags, cycles, pose candidates, frame decisions and reinitializations."""

    def __init__(self, folder):
        folder = Path(folder)
        self.tags = read_csv(folder / "tags.csv")
        self.summary = {name: values[0] for name, values in read_csv(folder / "summary.csv").items()}
        cycles = read_csv(folder / "cycles.csv")
        self.times = cycles["time"]
        self.truth = np.column_stack([cycles["true_x"], cycles["true_y"], cycles["true_yaw"]])
        self.has_pose = cycles["has_pose"] == 1
        self.estimate = np.column_stack([cycles["x"], cycles["y"], cycles["yaw"]])
        self.health = cycles["health"].astype(int)
        self.covariance = np.stack([np.column_stack([cycles["xx"], cycles["xy"]]), np.column_stack([cycles["xy"], cycles["yy"]])], axis=1)
        self.error = np.where(self.has_pose, np.hypot(*(self.estimate[:, :2] - self.truth[:, :2]).T), np.nan)
        self.candidates = read_csv(folder / "candidates.csv")
        self.frames = read_csv(folder / "frames.csv")
        self.reinit_times = read_csv(folder / "reinits.csv")["time"]


def draw_tags(axes, run):
    axes.scatter(run.tags["x"], run.tags["y"], marker="s", s=22, color=style.TAG, zorder=2)
    axes.quiver(run.tags["x"], run.tags["y"], np.cos(run.tags["yaw"]), np.sin(run.tags["yaw"]), color=style.TAG, scale=28, width=0.003,
                zorder=2)


def style_panel(axes):
    axes.set_facecolor(style.PANEL)
    axes.grid(color=style.GRID, linewidth=0.6)
    axes.tick_params(length=0, labelsize=10)
    for spine in axes.spines.values():
        spine.set_visible(False)


def draw_health(axes, run):
    """Draws the health over time as colored spans, with the states named."""
    style_panel(axes)
    axes.set_ylim(0, 1)
    axes.set_yticks([])
    axes.grid(False)
    changes = np.flatnonzero(np.diff(run.health)) + 1
    starts = np.concatenate([[0], changes])
    ends = np.concatenate([changes, [len(run.health) - 1]])
    for start, end in zip(starts, ends):
        axes.axvspan(run.times[start], run.times[end], color=HEALTH_COLORS[run.health[start]], alpha=0.85, linewidth=0)
    axes.set_ylabel("health", rotation=0, ha="right", va="center", labelpad=8)


def draw_frames(axes, run):
    """Draws each frame as a tick in its camera's row: accepted in the localizer's color, rejected in red."""
    style_panel(axes)
    axes.grid(False)
    cameras = sorted(set(run.frames["camera"].astype(int)))
    rows = {camera: index for index, camera in enumerate(cameras)}
    row = np.array([rows[int(camera)] for camera in run.frames["camera"]])
    accepted = run.frames["decision"] == ACCEPTED
    axes.scatter(run.frames["time"][accepted], row[accepted], marker="|", s=40, linewidths=1.2, color=style.GTSAM)
    axes.scatter(run.frames["time"][~accepted], row[~accepted], marker="|", s=40, linewidths=1.2, color=style.OTHER)
    axes.set_ylim(-0.7, len(cameras) - 0.3)
    axes.set_yticks(range(len(cameras)))
    axes.set_yticklabels([f"camera {camera}" for camera in cameras], fontsize=9)


def create_curtain(axes):
    """A panel-colored rectangle over the part of a timeline that has not happened yet; move it with set_curtain."""
    curtain = Rectangle((0, 0), 0, 1, transform=axes.get_xaxis_transform(), color=style.PANEL, zorder=10, linewidth=0)
    axes.add_patch(curtain)
    return curtain


def set_curtain(curtain, now, end):
    curtain.set_x(now)
    curtain.set_width(max(end - now, 0) + 1)


def field_limits(points, margin, length, width):
    """Limits around the points, inside the field and a little beyond it."""
    x_low, x_high = points[:, 0].min() - margin, points[:, 0].max() + margin
    y_low, y_high = points[:, 1].min() - margin, points[:, 1].max() + margin
    return (max(x_low, -0.5), min(x_high, length + 0.5)), (max(y_low, -0.5), min(y_high, width + 0.5))


def frame_times(start, end, speed, fps=30):
    """The log time of each video frame, ending exactly at the end."""
    count = int((end - start) / speed * fps) + 2
    return np.minimum(start + np.arange(count) * speed / fps, end)
