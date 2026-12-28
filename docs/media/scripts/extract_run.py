# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Extracts from an AdvantageKit log (.wpilog) the series an animation draws, into a small .npz file: the true pose, GTSAMLocalizer's
pose, another estimator's pose, optionally the wheels' own pose, and where the field's tags really are; for a run that learns the
field, also the official layout and the learned map over time. A log is many megabytes; the extract is what the runs/ folder keeps.

python extract_run.py <log.wpilog> <out.npz> (--truth-key K | --truth-samples-key K --truth-sample-times-key K) --estimate-key K
                      --other-key K (--tags-key K | --tags-layout <layout.json>) [--wheels-key K]
                      [--official-key K --map-key K --map-ids-key K]

Poses are struct:Pose2d entries and tag poses struct:Pose3d[] entries; the tags' array is indexed by tag ID minus one, and the map IDs are
an int64[] entry that gives the tag ID of each of the map's poses. On a field built exactly to its layout, --tags-layout reads the tags
from a WPILib AprilTagFieldLayout JSON file instead (such as 2026-rebuilt-welded.json, from WPILib's apriltag library).

A truth logged once a loop is the true pose at the loop's time. A robot project can instead log, each loop, the true poses at the times it
simulated them: a struct:Pose2d[] entry and a double[] entry of their times (--truth-samples-key, --truth-sample-times-key), which the
extract keeps at their own times.
"""
import argparse
import json

import numpy as np

import wpilog


def read_truth_samples(sample_records, time_records):
    """Returns (times, poses) of the true poses a robot project logs each loop at the times it simulated them, in time order."""
    times_by_record = dict(time_records)
    samples = {}
    for record_time, raw in sample_records:
        poses = np.frombuffer(raw, dtype="<f8").reshape(-1, 3)
        times = times_by_record.get(record_time)
        if times is not None and len(times) == len(poses):
            for time, pose in zip(times, poses):
                samples[float(time)] = pose
    ordered = sorted(samples)
    return np.array(ordered), np.array([samples[time] for time in ordered])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log")
    parser.add_argument("output")
    truth = parser.add_mutually_exclusive_group(required=True)
    truth.add_argument("--truth-key")
    truth.add_argument("--truth-samples-key")
    parser.add_argument("--truth-sample-times-key")
    parser.add_argument("--estimate-key", required=True)
    parser.add_argument("--other-key", required=True)
    tags = parser.add_mutually_exclusive_group(required=True)
    tags.add_argument("--tags-key")
    tags.add_argument("--tags-layout")
    parser.add_argument("--wheels-key")
    parser.add_argument("--official-key")
    parser.add_argument("--map-key")
    parser.add_argument("--map-ids-key")
    arguments = parser.parse_args()
    if bool(arguments.truth_samples_key) != bool(arguments.truth_sample_times_key):
        parser.error("--truth-samples-key and --truth-sample-times-key come together")

    keys = [arguments.truth_key or arguments.truth_samples_key, arguments.estimate_key, arguments.other_key]
    keys += [key for key in (arguments.truth_sample_times_key, arguments.tags_key, arguments.wheels_key, arguments.official_key,
                             arguments.map_key, arguments.map_ids_key) if key]
    records = wpilog.read_entries(arguments.log, keys)
    series = {}
    if arguments.truth_samples_key:
        series["truth_times"], series["truth"] = read_truth_samples(records[arguments.truth_samples_key],
                                                                    records[arguments.truth_sample_times_key])
    poses = [("truth", arguments.truth_key)] if arguments.truth_key else []
    poses += [("estimate", arguments.estimate_key), ("other", arguments.other_key)]
    if arguments.wheels_key:
        poses.append(("wheels", arguments.wheels_key))
    for name, key in poses:
        series[name + "_times"], series[name] = wpilog.read_pose2d(records[key])
    if arguments.tags_key:
        series["tags"] = wpilog.read_pose3d_arrays(records[arguments.tags_key])[1][0]
    else:
        layout = json.loads(open(arguments.tags_layout, encoding="utf-8").read())
        tags = np.full((max(tag["ID"] for tag in layout["tags"]), 7), np.nan)
        for tag in layout["tags"]:
            translation, quaternion = tag["pose"]["translation"], tag["pose"]["rotation"]["quaternion"]
            tags[tag["ID"] - 1] = [translation["x"], translation["y"], translation["z"], quaternion["W"], quaternion["X"], quaternion["Y"],
                                   quaternion["Z"]]
        series["tags"] = tags
    if arguments.official_key:
        series["official_tags"] = wpilog.read_pose3d_arrays(records[arguments.official_key])[1][0]
    if arguments.map_key:
        series["map_times"], maps = wpilog.read_pose3d_arrays(records[arguments.map_key])
        series["maps"] = np.array(maps)
        series["map_ids"] = records[arguments.map_ids_key][0][1]
    np.savez_compressed(arguments.output, **series)
    print(", ".join(f"{name} {np.shape(values)}" for name, values in series.items()))


if __name__ == "__main__":
    main()
