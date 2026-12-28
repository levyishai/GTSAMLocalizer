# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Writes a small AdvantageScope robot model with one camera: a chassis with bumpers (model.glb) and the camera as a separate component
(model_0.glb), whose pose AdvantageScope takes from a Pose3d[] source, so a robot and its ghosts can each show a camera at their own
mount. Both are authored in AdvantageScope's robot frame (x forward, y left, z up), so the config needs no rotations.
python make_camera_robot.py <AdvantageScope userAssets folder>"""
import json
import struct
import sys
from pathlib import Path

import numpy as np


def box(center, size):
    """A box's triangles (positions, normals, indices), flat-shaded."""
    cx, cy, cz = center
    hx, hy, hz = (s / 2 for s in size)
    positions, normals, indices = [], [], []
    faces = [((1, 0, 0), [(1, -1, -1), (1, 1, -1), (1, 1, 1), (1, -1, 1)]),
             ((-1, 0, 0), [(-1, 1, -1), (-1, -1, -1), (-1, -1, 1), (-1, 1, 1)]),
             ((0, 1, 0), [(1, 1, -1), (-1, 1, -1), (-1, 1, 1), (1, 1, 1)]),
             ((0, -1, 0), [(-1, -1, -1), (1, -1, -1), (1, -1, 1), (-1, -1, 1)]),
             ((0, 0, 1), [(-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)]),
             ((0, 0, -1), [(-1, 1, -1), (1, 1, -1), (1, -1, -1), (-1, -1, -1)])]
    for normal, corners in faces:
        base = len(positions)
        for sx, sy, sz in corners:
            positions.append((cx + sx * hx, cy + sy * hy, cz + sz * hz))
            normals.append(normal)
        indices += [base, base + 1, base + 2, base, base + 2, base + 3]
    return positions, normals, indices


def cylinder_x(center, radius, length, segments=24):
    """A cylinder along x (a lens), with caps."""
    cx, cy, cz = center
    positions, normals, indices = [], [], []
    angles = np.linspace(0, 2 * np.pi, segments, endpoint=False)
    for end in (-1, 1):
        for a in angles:
            positions.append((cx + end * length / 2, cy + radius * np.cos(a), cz + radius * np.sin(a)))
            normals.append((0, np.cos(a), np.sin(a)))
    for i in range(segments):
        j = (i + 1) % segments
        indices += [i, j, segments + j, i, segments + j, segments + i]
    for end in (-1, 1):
        center_index = len(positions)
        positions.append((cx + end * length / 2, cy, cz))
        normals.append((end, 0, 0))
        ring = len(positions)
        for a in angles:
            positions.append((cx + end * length / 2, cy + radius * np.cos(a), cz + radius * np.sin(a)))
            normals.append((end, 0, 0))
        for i in range(segments):
            j = (i + 1) % segments
            indices += [center_index, ring + i, ring + j] if end > 0 else [center_index, ring + j, ring + i]
    return positions, normals, indices


def write_glb(path, parts):
    """parts: a list of (positions, normals, indices, rgba, metallic, roughness); one mesh with a primitive per part."""
    binary = bytearray()
    buffer_views, accessors, primitives, materials = [], [], [], []
    for positions, normals, indices, rgba, metallic, roughness in parts:
        p = np.asarray(positions, dtype="<f4")
        n = np.asarray(normals, dtype="<f4")
        i = np.asarray(indices, dtype="<u4")
        for array, target in ((p, 34962), (n, 34962), (i, 34963)):
            while len(binary) % 4:
                binary += b"\0"
            buffer_views.append({"buffer": 0, "byteOffset": len(binary), "byteLength": array.nbytes, "target": target})
            binary += array.tobytes()
        base = len(buffer_views) - 3
        accessors.append({"bufferView": base, "componentType": 5126, "count": len(p), "type": "VEC3",
                          "min": p.min(axis=0).tolist(), "max": p.max(axis=0).tolist()})
        accessors.append({"bufferView": base + 1, "componentType": 5126, "count": len(n), "type": "VEC3"})
        accessors.append({"bufferView": base + 2, "componentType": 5125, "count": len(i), "type": "SCALAR"})
        materials.append({"pbrMetallicRoughness": {"baseColorFactor": rgba, "metallicFactor": metallic, "roughnessFactor": roughness}})
        primitives.append({"attributes": {"POSITION": len(accessors) - 3, "NORMAL": len(accessors) - 2}, "indices": len(accessors) - 1,
                           "material": len(materials) - 1})
    while len(binary) % 4:
        binary += b"\0"
    document = {"asset": {"version": "2.0", "generator": "make_camera_robot.py"}, "scene": 0, "scenes": [{"nodes": [0]}],
                "nodes": [{"mesh": 0}], "meshes": [{"primitives": primitives}], "materials": materials, "accessors": accessors,
                "bufferViews": buffer_views, "buffers": [{"byteLength": len(binary)}]}
    text = json.dumps(document).encode("utf-8")
    while len(text) % 4:
        text += b" "
    with open(path, "wb") as file:
        file.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(text) + 8 + len(binary)))
        file.write(struct.pack("<II", len(text), 0x4E4F534A) + text)
        file.write(struct.pack("<II", len(binary), 0x004E4942) + bytes(binary))


def main():
    folder = Path(sys.argv[1]) / "Robot_CameraBot"
    folder.mkdir(parents=True, exist_ok=True)
    gray, dark, blue, black = [0.55, 0.57, 0.6, 1], [0.18, 0.19, 0.21, 1], [0.13, 0.33, 0.85, 1], [0.03, 0.03, 0.04, 1]
    chassis = [
        (*box((0, 0, 0.07), (0.56, 0.56, 0.06)), gray, 0.3, 0.6),
        # Bumpers around the frame.
        (*box((0.3, 0, 0.09), (0.06, 0.68, 0.1)), blue, 0.0, 0.8),
        (*box((-0.3, 0, 0.09), (0.06, 0.68, 0.1)), blue, 0.0, 0.8),
        (*box((0, 0.31, 0.09), (0.56, 0.06, 0.1)), blue, 0.0, 0.8),
        (*box((0, -0.31, 0.09), (0.56, 0.06, 0.1)), blue, 0.0, 0.8),
        # A post under where the demo's camera sits, at (0.3, 0.25, 0.35) on the robot (the camera itself is the component).
        (*box((0.3, 0.25, 0.21), (0.03, 0.03, 0.24)), dark, 0.2, 0.7),
    ]
    write_glb(folder / "model.glb", chassis)
    # The camera, centered on its own origin, looking along +x: the component's pose is the robot-to-camera transform.
    camera = [
        (*box((-0.025, 0, 0), (0.05, 0.09, 0.06)), dark, 0.2, 0.5),
        (*cylinder_x((0.012, 0, 0), 0.018, 0.025), black, 0.6, 0.3),
    ]
    write_glb(folder / "model_0.glb", camera)
    config = {"name": "Camera Bot", "isFTC": False, "rotations": [], "position": [0, 0, 0], "cameras": [],
              "components": [{"zeroedRotations": [], "zeroedPosition": [0, 0, 0]}]}
    (folder / "config.json").write_text(json.dumps(config, indent=2), encoding="utf-8")
    print("wrote", folder)
    # The same camera without the chassis, for the ghosts: each ghost then shows only its own camera, at its own mount.
    folder = Path(sys.argv[1]) / "Robot_CameraOnly"
    folder.mkdir(parents=True, exist_ok=True)
    write_glb(folder / "model.glb", [(*box((0, 0, 0), (0.001, 0.001, 0.001)), dark, 0.0, 1.0)])
    write_glb(folder / "model_0.glb", camera)
    config["name"] = "Camera Only"
    (folder / "config.json").write_text(json.dumps(config, indent=2), encoding="utf-8")
    print("wrote", folder)


if __name__ == "__main__":
    main()
