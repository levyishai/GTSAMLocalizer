# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Writes the docs-runs program's mount-learning run as a WPILib data log for AdvantageScope: the robot's true pose, camera 0's true,
configured and learned mounts (each as the camera component of a robot or a ghost), the ray each mount says the camera looks along,
and the tags.

python mount_learning_wpilog.py <mount-learning folder> <out.wpilog> [--ray-meters 3] [--slower 1] [--seconds <first seconds>]

Every entry is a struct-encoded Pose3d or Pose3d[] under /MountLearning/.
"""
import argparse
import struct
from pathlib import Path

import numpy as np
import wpiutil
import wpiutil.log

import simulation

# How often the log holds a pose, in its own (possibly slowed) time.
LOG_PERIOD_SECONDS = 0.01
# The log's first time stamp, for the schemas and whatever does not change, and what every record's time is later than: a time stamp
# of 0 would mean the computer's clock now.
FIRST_STAMP_MICROSECONDS = 1

SCHEMAS = [
    ("struct:Translation3d", "double x;double y;double z"),
    ("struct:Quaternion", "double w;double x;double y;double z"),
    ("struct:Rotation3d", "Quaternion q"),
    ("struct:Pose3d", "Translation3d translation;Rotation3d rotation"),
]


def quaternion_from_rpy(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = np.cos(roll / 2), np.sin(roll / 2), np.cos(pitch / 2), np.sin(pitch / 2), np.cos(yaw / 2), np.sin(yaw / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def multiply(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def rotate(q, v):
    return multiply(multiply(q, np.concatenate([[0], v])), q * np.array([1, -1, -1, -1]))[1:]


def compose(first, second):
    """Pose (x, y, z, qw, qx, qy, qz) first * second."""
    q1, q2 = np.asarray(first[3:]), np.asarray(second[3:])
    return np.concatenate([np.asarray(first[:3]) + rotate(q1, np.asarray(second[:3])), multiply(q1, q2)])


def encode(poses):
    return b"".join(struct.pack("<7d", *pose) for pose in poses)


def microseconds(time_seconds):
    return int(round(time_seconds * 1e6))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("output")
    parser.add_argument("--ray-meters", type=float, default=3.0)
    parser.add_argument("--slower", type=float, default=1.0, help="how many times slower than the run the log plays")
    parser.add_argument("--seconds", type=float, help="only the run's first seconds")
    arguments = parser.parse_args()

    folder = Path(arguments.run)
    cycles = simulation.read_csv(folder / "learning" / "cycles.csv")
    mounts = simulation.read_csv(folder / "mounts.csv")
    estimates = simulation.read_csv(folder / "mount-estimates.csv")
    tags = simulation.read_csv(folder / "learning" / "tags.csv")
    named = {name: np.concatenate([[mounts["x"][i], mounts["y"][i], mounts["z"][i]],
                                   quaternion_from_rpy(mounts["roll"][i], mounts["pitch"][i], mounts["yaw"][i])])
             for i, name in enumerate(mounts["mount"])}

    first = FIRST_STAMP_MICROSECONDS
    log = wpiutil.DataLogWriter(str(Path(arguments.output).resolve()))
    for name, schema in SCHEMAS:
        log.addSchema(name, "structschema", schema, first)

    def entry(name, kind):
        return wpiutil.log.RawLogEntry(log, "/MountLearning/" + name, "", kind, first)

    robot = entry("TruePose", "struct:Pose3d")
    components = {name: entry(name.capitalize() + "Mount", "struct:Pose3d[]") for name in ("true", "configured", "learned")}
    rays = {name: entry(name.capitalize() + "Ray", "struct:Pose3d[]") for name in ("true", "configured", "learned")}
    tag_poses = entry("Tags", "struct:Pose3d[]")
    tag_ids = wpiutil.log.IntegerArrayLogEntry(log, "/MountLearning/TagIDs", first)

    tag_rows = [np.concatenate([[tags["x"][i], tags["y"][i], tags["z"][i]], quaternion_from_rpy(0, 0, tags["yaw"][i])])
                for i in range(len(tags["id"]))]
    tag_poses.append(encode(tag_rows), first)
    tag_ids.append([int(i) for i in tags["id"]], first)
    components["true"].append(encode([named["true"]]), first)
    components["configured"].append(encode([named["configured"]]), first)
    # Until its first estimate is reported, the localizer's mount is the configured one.
    components["learned"].append(encode([named["configured"]]), first)

    learned_times = estimates["time"]
    learned = [np.concatenate([[estimates["x"][i], estimates["y"][i], estimates["z"][i]],
                               [estimates["qw"][i], estimates["qx"][i], estimates["qy"][i], estimates["qz"][i]]]) for i in range(len(learned_times))]
    start = cycles["time"][0]
    end = start + arguments.seconds if arguments.seconds else cycles["time"][-1]
    ray_end = np.array([arguments.ray_meters, 0, 0, 1, 0, 0, 0])
    # The run's poses interpolated to one every LOG_PERIOD_SECONDS of the log, so the robot moves smoothly when the log is slowed down.
    times = np.arange(start, end, LOG_PERIOD_SECONDS / arguments.slower)
    xs = np.interp(times, cycles["time"], cycles["true_x"])
    ys = np.interp(times, cycles["time"], cycles["true_y"])
    yaws = np.interp(times, cycles["time"], np.unwrap(cycles["true_yaw"]))
    newest_shown = -1
    for time, x, y, yaw in zip(times, xs, ys, yaws):
        stamp = microseconds((time - start) * arguments.slower) + FIRST_STAMP_MICROSECONDS
        pose = np.concatenate([[x, y, 0], quaternion_from_rpy(0, 0, yaw)])
        robot.append(encode([pose]), stamp)
        newest = np.searchsorted(learned_times, time, side="right") - 1
        current = {"true": named["true"], "configured": named["configured"],
                   "learned": learned[newest] if newest >= 0 else named["configured"]}
        if newest > newest_shown:
            components["learned"].append(encode([current["learned"]]), stamp)
            newest_shown = newest
        for name, mount in current.items():
            camera = compose(pose, mount)
            rays[name].append(encode([camera, compose(camera, ray_end)]), stamp)
    log.flush()
    log.stop()
    print(f"wrote {arguments.output}: {len(times)} poses, {newest_shown + 1} estimates, {(end - start) * arguments.slower:.1f} s long")


if __name__ == "__main__":
    main()
