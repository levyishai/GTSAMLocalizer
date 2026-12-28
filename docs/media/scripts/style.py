# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""The look shared by the documentation's animations, and their encoding."""
import shutil

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FFMpegWriter  # noqa: E402

BACKGROUND = "#1e1f24"
PANEL = "#26282e"
GRID = "#3a3d45"
TEXT = "#e6e7ea"
MUTED = "#9aa0a6"
# The same as the AdvantageScope videos: the true pose blue, GTSAMLocalizer green, WPILib's estimator (or a wrong value) red.
TRUTH = "#5b8cff"
GTSAM = "#3fcf78"
OTHER = "#ef6b62"
# A health of OK: the green of an accepted frame.
GOOD = GTSAM
TAG = "#d9d9d9"
LAYOUT = "#8a8f98"
WARNING = "#f2b94a"

WIDTH_PIXELS, HEIGHT_PIXELS, DPI = 1280, 720, 100
FIELD_LENGTH_METERS, FIELD_WIDTH_METERS = 16.541, 8.069


def create_figure():
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 12,
        "text.color": TEXT,
        "axes.labelcolor": MUTED,
        "axes.edgecolor": GRID,
        "xtick.color": MUTED,
        "ytick.color": MUTED,
        "axes.facecolor": PANEL,
        "figure.facecolor": BACKGROUND,
        "savefig.facecolor": BACKGROUND,
        "legend.frameon": False,
    })
    return plt.figure(figsize=(WIDTH_PIXELS / DPI, HEIGHT_PIXELS / DPI), dpi=DPI)


def create_writer(fps=30):
    ffmpeg = shutil.which("ffmpeg") or r"C:\ffmpeg\bin\ffmpeg.exe"
    plt.rcParams["animation.ffmpeg_path"] = ffmpeg
    return FFMpegWriter(fps=fps, codec="libx264",
                        extra_args=["-pix_fmt", "yuv420p", "-crf", "27", "-preset", "slow", "-movflags", "+faststart"])


def save(figure, draw, times, output, preview_time=None, fps=30):
    """Draws each of the times with draw(time) into the video at output, or, with a preview time, only that still, as a PNG."""
    if preview_time is not None:
        draw(preview_time)
        figure.savefig(output, dpi=DPI)
        return
    from matplotlib.animation import FuncAnimation
    FuncAnimation(figure, draw, frames=times, blit=False).save(output, writer=create_writer(fps))


def draw_legend(figure, x, y, legend, fontsize=12, align="left"):
    """A row of (color, label) pairs at (x, y) in figure coordinates; with align="right", the row ends at x."""
    from matplotlib.lines import Line2D
    artists, position = [], 0.0
    for color, label in legend:
        line = Line2D([position, position + 0.018], [y, y], color=color, linewidth=4, transform=figure.transFigure)
        text = figure.text(position + 0.024, y, label, fontsize=fontsize, color=MUTED, va="center")
        figure.canvas.draw()
        position = text.get_window_extent().transformed(figure.transFigure.inverted()).x1 + 0.025
        artists.append((line, text))
    shift = x if align == "left" else x - (position - 0.025)
    for line, text in artists:
        line.set_xdata(np.asarray(line.get_xdata()) + shift)
        text.set_x(text.get_position()[0] + shift)
        figure.add_artist(line)


def draw_title(figure, title, legend):
    """The title at the top left, and under it a legend of (color, label) pairs."""
    figure.text(0.05, 0.955, title, fontsize=15, color=TEXT, va="center")
    draw_legend(figure, 0.05, 0.905, legend)


def style_field_axes(axes):
    axes.set_aspect("equal")
    axes.set_facecolor(PANEL)
    axes.tick_params(length=0, labelsize=10)
    for spine in axes.spines.values():
        spine.set_visible(False)
    axes.grid(color=GRID, linewidth=0.6)
    axes.set_xlabel("x (m)")
    axes.set_ylabel("y (m)")


def draw_field_outline(axes):
    axes.plot([0, FIELD_LENGTH_METERS, FIELD_LENGTH_METERS, 0, 0], [0, 0, FIELD_WIDTH_METERS, FIELD_WIDTH_METERS, 0], color=LAYOUT,
              linewidth=1.2)


def robot_outline(x, y, heading, size=0.75):
    """The corners of a square robot, with its front marked, as two lists of x and y."""
    half = size / 2
    corners = np.array([[half, half], [-half, half], [-half, -half], [half, -half], [half, half], [0, 0], [half, 0]])
    rotation = np.array([[np.cos(heading), -np.sin(heading)], [np.sin(heading), np.cos(heading)]])
    points = corners @ rotation.T + np.array([x, y])
    return points[:, 0], points[:, 1]
