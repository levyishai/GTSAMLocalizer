package first.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.subsystems.vision.VisionIO.PoseObservationType;
import first.robot.subsystems.vision.VisionIO.VisionIOInputs;
import java.io.ByteArrayOutputStream;
import java.io.DataOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.RawPublisher;

/**
 * Gives the Limelight IO results in the form WPILib's driver reads them, MessagePack over
 * NetworkTables. It checks how they are read, not that a Limelight's corners and times mean what
 * the IO takes them for.
 */
class VisionIOLimelightTest {
  private static final double[] CAMERA_MATRIX = {740, 0, 630, 0, 745, 430, 0, 0, 1};
  private static final double TIME_TOLERANCE_SECONDS = 1e-9;
  private static int limelightCount = 0;

  private RawPublisher publisher;
  private VisionIOLimelight io;

  /** The driver always uses the default instance, so each test has a Limelight of its own name. */
  @BeforeEach
  void createLimelight() {
    assertTrue(HAL.initialize());
    final String name = "limelight-test" + limelightCount++;
    io = new VisionIOLimelight(name, VisionConstants.robotToCamera0, () -> Rotation2d.ZERO);
    publisher =
        NetworkTableInstance.getDefault()
            .getRawTopic("/" + name + "/results_msgpack")
            .publish("msgpack", PubSubOption.SEND_ALL);
  }

  @AfterEach
  void closeLimelight() {
    publisher.close();
  }

  @Test
  void everyFrameBetweenTwoLoopsIsRead() throws IOException {
    publish(2_000_000_000L, 10, 20, List.of(tag(7, 10, 40, 50, 41, 51, 5, 11, 4)));
    publish(
        2_020_000_000L,
        11,
        21,
        List.of(tag(7, 12, 40, 52, 41, 53, 5, 13, 4), tag(8, 110, 40, 150, 41, 151, 5, 111, 4)));
    final VisionIOInputs inputs = new VisionIOInputs();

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
    assertEquals(1, inputs.poseObservations[0].tagCount());
    assertEquals(5.5, inputs.poseObservations[0].pose().getX(), 1e-12);
    assertEquals(Math.toRadians(90), inputs.poseObservations[0].pose().getRotation().getZ(), 1e-12);
    assertEquals(PoseObservationType.MEGATAG_2, inputs.poseObservations[1].type());
    assertEquals(2, inputs.poseObservations[2].tagCount());

    io.updateInputs(inputs);
    assertEquals(0, inputs.frameTimestamps.length);
    assertEquals(0, inputs.poseObservations.length);
  }

  @Test
  void tagsWithoutCornersGiveNoFrameButKeepThePoses() throws IOException {
    publisher.set(new byte[] {(byte) 0xC1}, 1_000_000_000L); // Not MessagePack
    publish(2_000_000_000L, 10, 20, List.of(tag(7)));
    final VisionIOInputs inputs = new VisionIOInputs();

    io.updateInputs(inputs);

    assertEquals(0, inputs.frameTimestamps.length);
    assertEquals(2, inputs.poseObservations.length);
    assertArrayEquals(new int[] {7}, inputs.tagIds);
  }

  /** The calibration stays when a later result has none, or one the localizer cannot take. */
  @Test
  void theCalibrationIsReadFromTheResults() throws IOException {
    final VisionIOInputs inputs = new VisionIOInputs();
    io.updateInputs(inputs);
    assertEquals(0, inputs.cameraMatrix.length);
    assertEquals(0, inputs.distortionCoefficients.length);

    publishCalibration(1_000_000_000L, CAMERA_MATRIX, 0.1, -0.2, 0.003, 0.0004, 0.05);
    io.updateInputs(inputs);
    publishCalibration(2_000_000_000L, new double[9]);
    publishCalibration(3_000_000_000L, CAMERA_MATRIX, new double[14]);
    publish(4_000_000_000L, 10, 20, List.of());
    io.updateInputs(inputs);

    assertArrayEquals(CAMERA_MATRIX, inputs.cameraMatrix);
    assertArrayEquals(
        new double[] {0.1, -0.2, 0.003, 0.0004, 0.05, 0, 0, 0}, inputs.distortionCoefficients);
  }

  private void publishCalibration(long timeNanoseconds, double[] matrix, double... distortion)
      throws IOException {
    publisher.set(
        pack(Map.of("intrinsics", Map.of("cameramatrix", matrix, "distcoeffs", distortion))),
        timeNanoseconds);
  }

  private void publish(
      long timeNanoseconds,
      double captureLatencyMilliseconds,
      double pipelineLatencyMilliseconds,
      List<Object> tags)
      throws IOException {
    publisher.set(
        pack(
            Map.of(
                "v",
                1,
                "cl",
                captureLatencyMilliseconds,
                "tl",
                pipelineLatencyMilliseconds,
                "botpose",
                new double[] {5.5, 1, 0, 0, 0, 90},
                "botpose_orb",
                new double[] {5.6, 1, 0, 0, 0, 91},
                "botpose_avgdist",
                1.9,
                "Fiducial",
                tags)),
        timeNanoseconds);
  }

  private static Map<String, Object> tag(int id, double... corners) {
    final double[][] points = new double[corners.length / 2][];
    for (int i = 0; i < points.length; i++) {
      points[i] = new double[] {corners[2 * i], corners[2 * i + 1]};
    }
    return Map.of("fID", id, "ambig", 0.12, "fielded", 1, "pts", List.of((Object[]) points));
  }

  private static byte[] pack(Object value) throws IOException {
    final ByteArrayOutputStream bytes = new ByteArrayOutputStream();
    write(new DataOutputStream(bytes), value);
    return bytes.toByteArray();
  }

  /** Writes a value as MessagePack: maps and lists of up to 15 elements, and arrays as lists. */
  private static void write(DataOutputStream output, Object value) throws IOException {
    switch (value) {
      case Map<?, ?> map -> {
        output.writeByte(0x80 | map.size());
        for (Map.Entry<?, ?> entry : map.entrySet()) {
          write(output, entry.getKey());
          write(output, entry.getValue());
        }
      }
      case List<?> list -> {
        output.writeByte(0x90 | list.size());
        for (Object element : list) {
          write(output, element);
        }
      }
      case double[] numbers -> {
        output.writeByte(0x90 | numbers.length);
        for (double number : numbers) {
          write(output, number);
        }
      }
      case String text -> {
        output.writeByte(0xA0 | text.length());
        output.write(text.getBytes(StandardCharsets.US_ASCII));
      }
      case Integer number -> output.writeByte(number);
      case Double number -> {
        output.writeByte(0xCB);
        output.writeDouble(number);
      }
      default -> throw new IllegalArgumentException(value.toString());
    }
  }
}
