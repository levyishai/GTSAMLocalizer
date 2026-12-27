# Learning the field and the cameras

Real fields are not built exactly to their layout: a tag mounted by hand can be a few centimeters and a degree or two off, and a degree
of a tag's yaw moves the robot's estimate by about 7 cm at 4 m. The localizer can learn where the tags really are, and how the cameras
are mounted, from ordinary driving: the same measurements that constrain the robot's pose also constrain anything marked as unknown.

Every quantity has its own switch, `FIXED` (a known constant, the default) or `ESTIMATED` (an unknown with a prior around its configured
value):

| Quantity | Switch |
| --- | --- |
| Every tag's pose | `config.tagEstimation.mode` |
| A camera's mount, lens calibration and time offset | `cameraConfig.mountMode`, `intrinsicsMode`, `timeOffsetMode` |
| The wheel scale | `config.odometryScaleMode` |

For the cameras and the wheels, the offline [calibration](../calibration/calibrating-a-robot.md) is the better tool: it solves a whole log
at once and checks the result on data it was not fitted on. Live learning is for the field, at an event.

## Learning a field

| Mode | Setting | When |
| --- | --- | --- |
| Match | Tags `FIXED`, with a learned map loaded | Matches: nothing moves the map. |
| Learn | `TagEstimationConfig.createLearn()`: priors of 2 cm and 1.5° | A field whose layout is close to right. |
| Learn everything | `TagEstimationConfig.createLearnFull()`: priors of 10 cm and 5°, wide enough for a badly placed tag to move; a reference tag holds only its x, y and yaw | A field whose tags may be far off. The cameras must be calibrated and `FIXED`. |

```java
config.tagEstimation = TagEstimationConfig.createLearn();
runner.start(config, "");
```

Drive past every tag from several distances and angles, slowly; a tag seen only from far away or from one side keeps most of its prior.
Learning is for practice and calibration time, not for matches: it [costs solver time](../results/performance.md#what-drives-the-cost).

<figure>
<video controls autoplay loop muted playsinline src="../../media/learning-the-field.mp4"></video>
<figcaption>A simulated drive on a field whose tags are off the official layout, with one tag measured (a reference-tag gauge). The
close-ups follow, from above and at their true scale, the six tags the official layout puts farthest off: each learned position (green)
moves from the official one (×) toward where the tag really is (blue).</figcaption>
</figure>

### Gauges

Moving every tag and the robot together changes nothing the cameras see, so something must pin the learned map in place. That is the
**gauge**. In both gauges every estimated tag keeps a prior at its layout pose; they differ in what else holds the map:

- **`AVERAGE`** (the default): nothing else holds the map, so it sits where the layout is on average. One badly mounted tag barely
  moves anything. The map's shape is learned; its place as a whole follows the layout's average, which on a real field can itself be a
  centimeter or two off.
- **`REFERENCE_TAG`**: one tag (`referenceTagID`) is also held tightly at its layout pose, all of it or only its x, y and yaw
  (`referenceTagHold`), and the rest of the map is placed relative to it. Use a tag whose pose you measured: half a degree of error in
  that one tag turns the whole map, about 7 cm at 8 m.

## Saving and loading a map

A learned map carries over from practice into matches:

```java
// After practice: save what was learned. The callback runs once the map is ready: on the solver's thread with GTSAMAsyncRunner,
// and inside getStatus(), on the robot loop, with GTSAMCoprocessorRunner.
runner.exportMap().thenAccept(mapText -> {
    // An empty text means no localizer is running, it is faulted, or the export got no answer: keep the file that is there.
    if (mapText.isEmpty())
        return;
    try {
        Files.writeString(Filesystem.getOperatingDirectory().toPath().resolve("learned-map.txt"), mapText);
    } catch (IOException exception) {
        DriverStationErrors.reportWarning("The map cannot be saved: " + exception, false);
    }
});

// Before a match: load it (from a copy in src/main/deploy, say), with the tags FIXED.
config.tagEstimation = new TagEstimationConfig();
String mapText = "";                         // without a map, the localizer starts from the layout
try {
    mapText = Files.readString(Filesystem.getDeployDirectory().toPath().resolve("map.txt"));
} catch (IOException exception) {
    DriverStationErrors.reportWarning("The map cannot be read: " + exception, false);
}
runner.start(config, mapText);
```

`exportMap` returns a `CompletableFuture`, since the solver's thread produces the map. The library never reads or writes a map file
itself: robot code does, and should log the map text it loaded, so a replay loads the same map. The
[advanced example](../getting-started/examples.md#advanced) does both, and the
[AdvantageKit example](../getting-started/examples.md#advantagekit) does both behind its IO layer, with the map text as a logged
input. `GTSAMLocalizer.calculateMapHash(mapText)` gives
a short hash to log.

A map's tag poses are in the [coordinates](configuration.md#the-fields-coordinates) of the config it was learned with, and the map does not
say which. Load it only into a config with the same ones: a map learned with WPILib 2026, whose default origin was a corner of the field,
does not fit a 2027 config with the default origin.

After starting with a map, read `runner.getWarnings()` once it is done: a map text that cannot be read is ignored, the localizer
starts from the config's tags, and only the warnings say so.

Two more exports are for people:

- `runner.exportLayoutJson()`: the learned tags as a WPILib 2027 field layout JSON, which robot code loads with `Field.loadFromFile`.
  PhotonVision takes it as its field layout.
- `runner.exportCalibrationJson()`: every estimated quantity with its start value, its estimate, its standard deviation, and whether the
  data actually pinned it down.

`batch.freezeMap()` stops learning mid-run and keeps the pose: everything learned so far becomes fixed.

## Learning a camera's mount

Prefer the offline [calibration](../calibration/calibrating-a-robot.md), which finds the mounts from a log and checks them on data they
were not fitted on. To learn a mount live, drive in view of tags whose poses are right, with its `mountMode` set to `ESTIMATED`. Its
prior says how far the configured mount may be off, in the camera's own frame:

```java
CameraConfig camera = config.cameras.get(0);
camera.mountMode = EstimationMode.ESTIMATED;
camera.timeOffsetMode = EstimationMode.ESTIMATED;
// x, y and z in meters, then roll, pitch and yaw in radians: wider than the default of 1 cm and 1 degree, for a mount measured by hand.
camera.mountPriorStandardDeviations = new PoseStandardDeviations(0.02, 0.02, 0.02,
        Math.toRadians(2), Math.toRadians(2), Math.toRadians(2));
runner.start(config, "");

// Later: every estimated quantity, with its standard deviations, as JSON.
runner.exportCalibrationJson().thenAccept(json -> { /* save it */ });
```

While the robot turns, a camera whose frames are stamped late looks like a camera turned on its mount, so the time offset is estimated
with the mount unless the camera's clock is known to be right.

<figure>
<video controls autoplay loop muted playsinline src="../../media/learning-a-camera-mount.mp4"></video>
<figcaption>Simulated, at half speed: one of four cameras with its configured mount 2.2 cm and 1.9° off. Its angle is found from its
first frames and its position within 2.5 s. With the configured mount kept instead, the frame gate rejects every one of the camera's
frames.</figcaption>
</figure>

Once the mount is learned, copy it into the robot code and set the mode back to `FIXED`: while anything is estimated, the smoother updates
at most every `estimationUpdateIntervalSeconds` (0.1 s), so frames wait up to that long before they correct the pose, and the slow loops
get slower (see [performance](../results/performance.md#what-drives-the-cost)). The [advanced
example](../getting-started/examples.md#advanced) does both live steps: `LocalizationConstants.SHOULD_LEARN_CAMERA_MOUNTS`, and a
dashboard button that saves the calibration JSON.

## Watching it learn

When anything is estimated, a result carries an **estimation report** once a second (`result.estimationReport()`), and
`runner.createEstimationReport()` makes one on demand. For each quantity it gives the value, its standard deviations next to its
prior's, and whether the data **tightened** it (some standard deviation fell below half its prior's). For each tag it also says how it
was seen: how many frames, from what distances and angles, with what pixel error.

A quantity that is not tightened is mostly its prior: the data did not see enough of it to say.

`runner.getWarnings()` lists settings that work against each other, such as a camera's mount and lens calibration estimated together,
which trade off (the principal point against the mount's rotation).
