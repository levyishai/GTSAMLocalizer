"""Writes the docs-runs program's calibration run as a WPILib data log for AdvantageScope: the robot's true pose, the tags, and each tag
camera 0 sees placed on the field from the robot's pose through the configured mount and through the calibrated one.

python calibration_wpilog.py <run folder> <out.wpilog>

Every entry is a struct-encoded Pose3d or Pose3d[] under /Calibration/.
"""
import argparse
import struct
from pathlib import Path

import numpy as np
import wpiutil
import wpiutil.log

import simulation

SCHEMAS = [
    ("struct:Translation3d", "double x;double y;double z"),
    ("struct:Quaternion", "double w;double x;double y;double z"),
    ("struct:Rotation3d", "Quaternion q"),
    ("struct:Pose3d", "Translation3d translation;Rotation3d rotation"),
]
# A placed tag stays on screen this long after its frame, so the camera's frames read as a steady view rather than a flicker.
HOLD_SECONDS = 0.1


def pose_columns(table, name, index):
    return [table[f"{name}_{part}"][index] for part in ["x", "y", "z", "qw", "qx", "qy", "qz"]]


def encode(poses):
    return b"".join(struct.pack("<7d", *pose) for pose in poses)


def microseconds(time_seconds):
    return int(round(time_seconds * 1e6))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("output")
    arguments = parser.parse_args()

    folder = Path(arguments.run)
    truth = simulation.read_csv(folder / "truth.csv")
    tags = simulation.read_csv(folder / "tags.csv")
    placed = simulation.read_csv(folder / "placed-tags.csv")

    # Every record carries its own time stamp from the run (a time stamp of 0 would mean the computer's clock now).
    first = 1
    log = wpiutil.DataLogWriter(str(Path(arguments.output).resolve()))
    for name, schema in SCHEMAS:
        log.addSchema(name, "structschema", schema, first)
    true_pose = wpiutil.log.RawLogEntry(log, "/Calibration/TruePose", "", "struct:Pose3d", first)
    tag_poses = wpiutil.log.RawLogEntry(log, "/Calibration/Tags", "", "struct:Pose3d[]", first)
    tag_ids = wpiutil.log.IntegerArrayLogEntry(log, "/Calibration/TagIDs", first)
    placed_entries = {mount: wpiutil.log.RawLogEntry(log, f"/Calibration/Camera0/{label}", "", "struct:Pose3d[]", first)
                      for mount, label in [("configured", "TagsThroughConfiguredMount"), ("calibrated", "TagsThroughCalibratedMount")]}

    start = truth["time"][0]
    tag_poses.append(encode([pose_columns(tags, "tag", index) for index in range(len(tags["id"]))]), first)
    tag_ids.append([int(tag_id) for tag_id in tags["id"]], first)
    for index, time in enumerate(truth["time"]):
        true_pose.append(encode([pose_columns(truth, "robot", index)]), microseconds(time - start + 1e-6))

    frame_times = np.unique(placed["time"])
    for frame_index, time in enumerate(frame_times):
        rows = np.flatnonzero(placed["time"] == time)
        for mount, entry in placed_entries.items():
            entry.append(encode([pose_columns(placed, mount, row) for row in rows]), microseconds(time - start + 1e-6))
        next_time = frame_times[frame_index + 1] if frame_index + 1 < len(frame_times) else np.inf
        if next_time - time > HOLD_SECONDS:
            for entry in placed_entries.values():
                entry.append(b"", microseconds(time + HOLD_SECONDS - start + 1e-6))
    log.flush()
    log.stop()
    print(f"wrote {arguments.output}: {len(truth['time'])} poses, {len(frame_times)} frames of camera 0")


if __name__ == "__main__":
    main()
