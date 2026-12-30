package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringPublisher;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import frc.robot.subsystems.vision.VisionIO.VisionIOInputs;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * Gives the Limelight IO results in the form a Limelight publishes them, on a NetworkTables
 * instance of its own. It checks how they are read, not that a Limelight's corners and times mean
 * what the IO takes them for.
 */
class VisionIOLimelightTest {
  private static final String CALIBRATION =
      "{\"DISPLAY_NAME\":\"\",\"DISTORTION_COEFFICIENTS\":[0.1,-0.2,0.003,0.0004,0.05],"
          + "\"INTRINSICS_MATRIX\":[740.0,0.0,630.0,0.0,745.0,430.0,0.0,0.0,1.0],"
          + "\"REPROJECTION_ERROR\":0.7,\"RES_X\":1280.0,\"RES_Y\":800.0}";
  private static final double TIME_TOLERANCE_SECONDS = 1e-9;

  @TempDir Path directory;
  private NetworkTableInstance instance;
  private StringPublisher publisher;

  @BeforeEach
  void createLimelight() {
    assertTrue(HAL.initialize(500, 0));
    instance = NetworkTableInstance.create();
    publisher = instance.getStringTopic("/limelight/json").publish(PubSubOption.sendAll(true));
  }

  @AfterEach
  void closeLimelight() {
    publisher.close();
    instance.close();
  }

  @Test
  void everyFrameBetweenTwoLoopsIsRead() throws IOException {
    VisionIOLimelight io = createIO(CALIBRATION);
    publisher.set(createResults(tag(7, "[[10,40],[50,41],[51,5],[11,4]]"), 10, 20), 2_000_000);
    publisher.set(
        createResults(
            tag(7, "[[12,40],[52,41],[53,5],[13,4]]")
                + ","
                + tag(8, "[[110,40],[150,41],[151,5],[111,4]]"),
            11,
            21),
        2_020_000);
    VisionIOInputs inputs = new VisionIOInputs();

    io.updateInputs(inputs);

    // The time NetworkTables gives the results, less both latencies
    assertArrayEquals(new double[] {1.97, 1.988}, inputs.frameTimestamps, TIME_TOLERANCE_SECONDS);
    assertArrayEquals(new int[] {1, 2}, inputs.frameTagCounts);
    assertArrayEquals(new int[] {7, 7, 8}, inputs.frameTagIds);
    assertArrayEquals(
        new double[] {
          10, 40, 50, 41, 51, 5, 11, 4, 12, 40, 52, 41, 53, 5, 13, 4, 110, 40, 150, 41, 151, 5, 111,
          4
        },
        inputs.frameTagCorners);
    assertArrayEquals(new int[] {7, 8}, inputs.tagIds);

    // A pose solve has exactly its frame's time, by which the localizer finds the frame it is from
    assertEquals(4, inputs.poseObservations.length);
    assertEquals(PoseObservationType.MEGATAG_1, inputs.poseObservations[0].type());
    assertEquals(inputs.frameTimestamps[0], inputs.poseObservations[0].timestamp());
    assertEquals(0.12, inputs.poseObservations[0].ambiguity(), 1e-12);
    assertEquals(5.5, inputs.poseObservations[0].pose().getX(), 1e-12);
    assertEquals(Math.toRadians(90), inputs.poseObservations[0].pose().getRotation().getZ(), 1e-12);
    assertEquals(PoseObservationType.MEGATAG_2, inputs.poseObservations[1].type());

    io.updateInputs(inputs);
    assertEquals(0, inputs.frameTimestamps.length);
    assertEquals(0, inputs.poseObservations.length);
  }

  @Test
  void resultsInsideAnOlderVersionsWrapperAreRead() throws IOException {
    VisionIOLimelight io = createIO(CALIBRATION);
    publisher.set(
        "{\"Results\":" + createResults(tag(7, "[10,40,50,41,51,5,11,4]"), 10, 20) + "}",
        2_000_000);
    VisionIOInputs inputs = new VisionIOInputs();

    io.updateInputs(inputs);

    assertArrayEquals(new double[] {10, 40, 50, 41, 51, 5, 11, 4}, inputs.frameTagCorners);
  }

  @Test
  void tagsWithoutCornersGiveNoFrameButKeepThePoses() throws IOException {
    VisionIOLimelight io = createIO(CALIBRATION);
    publisher.set("not JSON", 1_000_000);
    publisher.set(createResults(tag(7, "[]"), 10, 20), 2_000_000);
    VisionIOInputs inputs = new VisionIOInputs();

    io.updateInputs(inputs);

    assertEquals(0, inputs.frameTimestamps.length);
    assertEquals(2, inputs.poseObservations.length);
    assertArrayEquals(new int[] {7}, inputs.tagIds);
  }

  @Test
  void aPoseOfZerosIsNotUsed() throws IOException {
    VisionIOLimelight io = createIO(CALIBRATION);
    publisher.set(
        createResults(tag(7, "[]"), 10, 20).replace("[5.6,6,0,0,0,91]", "[0,0,0,0,0,0]"),
        2_000_000);
    VisionIOInputs inputs = new VisionIOInputs();

    io.updateInputs(inputs);

    assertEquals(1, inputs.poseObservations.length);
    assertEquals(PoseObservationType.MEGATAG_1, inputs.poseObservations[0].type());
  }

  @Test
  void aMissingAmbiguityIsNotPerfectConfidence() throws IOException {
    assertEquals(1, readAmbiguity("{\"fID\":7,\"pts\":[]}"));
    assertEquals(1, readAmbiguity(tag(7, "[]") + ",{\"fID\":8,\"pts\":[]}"));
    assertEquals(1, readAmbiguity(""));
  }

  @Test
  void theAmbiguityIsTheLargestOfTheListedTags() throws IOException {
    assertEquals(0.12, readAmbiguity(tag(7, "[]")));
    assertEquals(0.9, readAmbiguity(tag(99, "[]") + ",{\"ambig\":0.9,\"fID\":7,\"pts\":[]}"));
  }

  @Test
  void theCalibrationIsReadWithAndWithoutItsWrapper() throws IOException {
    for (String text : new String[] {CALIBRATION, "{\"CALIBRATION_RESULT\":" + CALIBRATION + "}"}) {
      VisionIOInputs inputs = new VisionIOInputs();

      createIO(text).updateInputs(inputs);

      assertArrayEquals(new double[] {740, 0, 630, 0, 745, 430, 0, 0, 1}, inputs.cameraMatrix);
      assertArrayEquals(
          new double[] {0.1, -0.2, 0.003, 0.0004, 0.05, 0, 0, 0}, inputs.distortionCoefficients);
      assertFalse(inputs.connected);
    }
  }

  @Test
  void aMissingOrBrokenCalibrationLeavesTheCameraWithoutOne() throws IOException {
    VisionIOInputs inputs = new VisionIOInputs();

    createIO("{\"INTRINSICS_MATRIX\":[1,2,3]}").updateInputs(inputs);
    assertEquals(0, inputs.cameraMatrix.length);

    new VisionIOLimelight(
            instance, "limelight", () -> Rotation2d.kZero, directory.resolve("missing.cal"))
        .updateInputs(inputs);
    assertEquals(0, inputs.cameraMatrix.length);
    assertEquals(0, inputs.distortionCoefficients.length);
  }

  /** Returns the ambiguity of the MegaTag 1 pose of a result with these tags. */
  private double readAmbiguity(String tags) throws IOException {
    VisionIOLimelight io = createIO(CALIBRATION);
    VisionIOInputs inputs = new VisionIOInputs();
    // A result published before is read first
    io.updateInputs(inputs);
    publisher.set(createResults(tags, 10, 20));
    io.updateInputs(inputs);
    return inputs.poseObservations[0].ambiguity();
  }

  private VisionIOLimelight createIO(String calibration) throws IOException {
    Path path = directory.resolve("limelight.cal");
    Files.writeString(path, calibration);
    return new VisionIOLimelight(instance, "limelight", () -> Rotation2d.kZero, path);
  }

  private static String tag(int id, String corners) {
    return "{\"ambig\":0.12,\"fID\":" + id + ",\"pts\":" + corners + "}";
  }

  private static String createResults(String tags, double captureLatency, double pipelineLatency) {
    return "{\"Fiducial\":["
        + tags
        + "],\"botpose_wpiblue\":[5.5,6,0,0,0,90],\"botpose_orb_wpiblue\":[5.6,6,0,0,0,91],"
        + "\"botpose_tagcount\":1,\"botpose_avgdist\":1.9,\"tx\":1,\"ty\":2,\"cl\":"
        + captureLatency
        + ",\"tl\":"
        + pipelineLatency
        + "}";
  }
}
