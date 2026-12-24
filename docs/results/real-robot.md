# Real-robot validation

Every other result on this site comes from simulation. This page is for the tests on a real robot: the setup, how it is measured, the
runs and what each one tests, and the results. It is written so that any team can run the same tests on its own robot.

!!! info "Status"
    The setup and the runs are planned. The measurements and the results are not yet available.

## The setup

<div class="diagram" markdown>
![The test setup seen from above: two walls meeting at a corner, two tags on one wall and one on the other, and a robot with three cameras, one of them with a wrong calibration](../assets/diagrams/real-robot-setup.svg){ width="720" }
</div>

- **The space:** two walls meeting at a right angle, with open floor in front of them.
- **The tags:** three AprilTags, two on one wall and one on the other, so that from most of the floor the cameras see tags at different
  distances and from different directions.
- **The robot:** a swerve robot with three cameras. One of them is configured with a wrong calibration on purpose.

| Detail | Value |
| --- | --- |
| Robot and drivetrain | Not yet available |
| Cameras and coprocessors | Not yet available |
| Tags (family and size) | Not yet available |
| Library version | Not yet available |

### The camera with a wrong calibration

One camera runs with a wrong calibration in every run. On a real robot, one camera with a stale calibration, or a mount that moved
after a hit, is common; this camera shows what it does. It tests:

- whether the frame gate and the robust loss keep one miscalibrated camera from pulling the pose that the other two agree on;
- whether the frame reports single that camera out;
- whether `gtsamcalibrator`, run on the same logs, flags or corrects its calibration.

## Measuring the tags

The tags are measured, not taken from a drawing, so the learned map can be checked against them:

1. **Height:** the height of each tag's center above the floor.
2. **No roll or pitch:** each tag is mounted upright and square to the floor, checked with a level.
3. **Distances:** the distances between the tags' centers.

Together these give each tag's pose relative to the others: the setup's own layout.

| Measurement | Value |
| --- | --- |
| Tag 1, height | Not yet available |
| Tag 2, height | Not yet available |
| Tag 3, height | Not yet available |
| Tag 1 to tag 2 | Not yet available |
| Tag 1 to tag 3 | Not yet available |
| Tag 2 to tag 3 | Not yet available |

## Ground truth

How the robot's true pose is measured during the runs: not yet available.

## The runs

Each run is one log, and each tests something different:

| Run | The robot | What it tests |
| --- | --- | --- |
| 1. Far | Drives far from the tags. | Accuracy when the tags are small in the image, and the handling of far tags. |
| 2. Close | Drives close to the tags. | The best case: large tags, many pixels per corner, and the lens model toward the edges of the image. |
| 3. Far and close at once | Stays far from some tags and close to others. | How near and far tags in view at the same time are weighed against each other. |
| 4. Close, then far | Starts close to the tags and ends far from them. | Whether the pose stays accurate, and its reported uncertainty grows to match, as the tags recede. |
| 5. Far, then close | Starts far from the tags and ends close to them. | Starting from a weak view, and converging as the tags grow in the image. |
| 6. Unusual driving | Fast turns, sudden stops, spinning while driving. | Odometry under slip and collisions, the cameras' timing, and frames blurred by motion. |
| 7. Back to a known spot | Leaves a marked spot on the floor and returns to it. | Repeatability: the pose at the same spot, before and after. |
| 8. A long drive, then a known offset | Drives a lot, then stops 1 m from a marked spot. | Accuracy after a long run, against a distance measured on the floor. |

Every run records an AdvantageKit log and a [batch file](../using/logging-and-replay.md#batch-files), so each result can be replayed,
and solved again with other settings.

## Results

Not yet available.

## Running these tests on your robot

The setup needs a corner, three tags and a tape measure; runs 7 and 8 need nothing more, since their reference is a spot marked on the
floor.

1. Mount the tags and measure them as [above](#measuring-the-tags).
2. Calibrate the cameras and the wheels: [calibrating a robot](../calibration/calibrating-a-robot.md).
3. Record each run as a log, with a batch file.
4. Compare the localizer's pose with the marked spots (runs 7 and 8), and with your ground truth, if you have one.
