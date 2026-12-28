# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Reads AdvantageKit logs (.wpilog) into numpy arrays, for the documentation's animations.

Needs robotpy-wpiutil and numpy (pip install robotpy-wpiutil numpy).
"""
from collections import defaultdict

import numpy as np
from wpiutil.log import DataLogReader


def _decode(record, type_name):
    if type_name == "double":
        return record.getDouble()
    if type_name == "int64":
        return record.getInteger()
    if type_name == "boolean":
        return record.getBoolean()
    if type_name == "string":
        return record.getString()
    if type_name == "double[]":
        return np.array(record.getDoubleArray())
    if type_name == "int64[]":
        return np.array(record.getIntegerArray())
    # Raw values and AdvantageKit's structs: the bytes.
    return bytes(record.getRaw())


def read_entries(path, names):
    """Reads the named entries of a log.

    Returns a dict from name to a list of (time in seconds, value), in log order. A record refers to the reader's buffer, so each is
    decoded as it is read.
    """
    wanted = set(names)
    entry_types = {}
    values = defaultdict(list)
    for record in DataLogReader(path):
        if record.isStart():
            start = record.getStartData()
            if start.name in wanted:
                entry_types[start.entry] = (start.name, start.type)
            continue
        if record.isControl() or record.getEntry() not in entry_types:
            continue
        name, type_name = entry_types[record.getEntry()]
        values[name].append((record.getTimestamp() / 1e6, _decode(record, type_name)))
    return values


def read_pose2d(records):
    """Returns (times, poses), poses an (n, 3) array of x, y and heading, from struct:Pose2d records."""
    times, poses = [], []
    for time, raw in records:
        array = np.frombuffer(raw, dtype="<f8")
        if array.size == 3:
            times.append(time)
            poses.append(array)
    return np.array(times), np.array(poses)


def read_pose3d_arrays(records):
    """Returns (times, arrays), each a (k, 7) array of x, y, z, qw, qx, qy, qz, from struct:Pose3d[] records."""
    times, arrays = [], []
    for time, raw in records:
        array = np.frombuffer(raw, dtype="<f8")
        if array.size % 7 == 0:
            times.append(time)
            arrays.append(array.reshape(-1, 7))
    return np.array(times), arrays


def read_values(records):
    """Returns (times, values) as arrays, from records of numbers."""
    return np.array([time for time, _ in records]), np.array([value for _, value in records])


def yaw_of(poses):
    """The yaw of (k, 7) poses."""
    qw, qx, qy, qz = poses[:, 3], poses[:, 4], poses[:, 5], poses[:, 6]
    return np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def sample(times, values, at_times):
    """For each of at_times, the newest value at or before it (the first value before the first time)."""
    indices = np.clip(np.searchsorted(times, at_times, side="right") - 1, 0, len(times) - 1)
    return values[indices]


def interpolate(times, poses, at_times):
    """(k, 3) poses (x, y and heading) at at_times, interpolated between the two around each, the heading the short way round."""
    heading = np.unwrap(poses[:, 2])
    return np.column_stack([np.interp(at_times, times, poses[:, 0]), np.interp(at_times, times, poses[:, 1]),
                            np.interp(at_times, times, heading)])
