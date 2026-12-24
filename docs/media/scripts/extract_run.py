"""Extracts from an AdvantageKit log (.wpilog) the series an animation draws, into a small .npz file: the true pose, GTSAMLocalizer's
pose, another estimator's pose, and where the field's tags really are; for a run that learns the field, also the official layout and the
learned map over time. A log is many megabytes; the extract is what the runs/ folder keeps.

python extract_run.py <log.wpilog> <out.npz> --truth-key K --estimate-key K --other-key K --tags-key K
                      [--official-key K --map-key K --map-ids-key K]

Poses are struct:Pose2d entries and tag poses struct:Pose3d[] entries; the tags' array is indexed by tag ID minus one, and the map IDs are
an int64[] entry that gives the tag ID of each of the map's poses.
"""
import argparse

import numpy as np

import wpilog


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log")
    parser.add_argument("output")
    parser.add_argument("--truth-key", required=True)
    parser.add_argument("--estimate-key", required=True)
    parser.add_argument("--other-key", required=True)
    parser.add_argument("--tags-key", required=True)
    parser.add_argument("--official-key")
    parser.add_argument("--map-key")
    parser.add_argument("--map-ids-key")
    arguments = parser.parse_args()

    keys = [arguments.truth_key, arguments.estimate_key, arguments.other_key, arguments.tags_key]
    keys += [key for key in (arguments.official_key, arguments.map_key, arguments.map_ids_key) if key]
    records = wpilog.read_entries(arguments.log, keys)
    series = {}
    for name, key in [("truth", arguments.truth_key), ("estimate", arguments.estimate_key), ("other", arguments.other_key)]:
        series[name + "_times"], series[name] = wpilog.read_pose2d(records[key])
    series["tags"] = wpilog.read_pose3d_arrays(records[arguments.tags_key])[1][0]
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
