# FRCGtsamLocalizer

A GTSAM-based robot localizer for FRC. It takes raw AprilTag corners, swerve odometry and resets, and estimates the robot's pose
with its uncertainty, using a fixed-lag smoother over a factor graph. Robot code uses it only through a vendordep.

## Layout

| Folder | Contents |
| --- | --- |
| `core/` | The C++17 solver. Depends on GTSAM and Eigen only, with no WPILib. Headers, sources and tests. |
| `simulator/` | A synthetic robot, cameras and field, with injected faults. The scenario tests use it. |
| `jni/`, `java/`, `tools/` | Arrive in later stages. |

## Building and testing (Windows, Visual Studio Build Tools 2022, CMake 3.24 or newer)

```
cmake --preset msvc
cmake --build --preset msvc-release
ctest --preset msvc-release
```

The `msvc-asan` preset builds and runs everything under AddressSanitizer.

To test with your own cameras, put them in `simulator/data/local/camera-rig.csv`, in the format of
`simulator/data/generic-camera-rig.csv`. That folder is not committed, and a scenario test checks the accuracy with it when it exists.

## Dependencies

| Dependency | License | Use |
| --- | --- | --- |
| GTSAM 4.3.0 | Simplified BSD (bundles Eigen 3.4, MPL2) | The solver |
| GoogleTest 1.17.0 | BSD-3-Clause | Tests only |

`simulator/data/2026-rebuilt-welded.csv` is converted from WPILib's 2026 field layout (BSD license, FIRST and WPILib contributors).

## Determinism

The core reads no clock, file or random number, uses ordered containers only, and is built single-threaded (no TBB, no Eigen
parallelism), so the same inputs give the same outputs bit for bit on the same platform. Different CPUs (x86 and ARM) can differ in
the last bits of floating point.
