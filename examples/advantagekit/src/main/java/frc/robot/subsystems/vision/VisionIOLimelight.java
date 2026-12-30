// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.vision;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.networktables.TimestampedString;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotController;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import java.util.function.Supplier;

/**
 * IO implementation for a Limelight that runs its own software (LimelightOS).
 *
 * <p><b>This has never run with a real Limelight.</b> Limelight does not document everything the
 * localizer needs, so parts of it are worked out from result dumps and calibration files that teams
 * published. They are listed below; check them on your Limelight before you trust the pose. A
 * Limelight that runs PhotonVision needs none of this: use {@link VisionIOPhotonVision}.
 *
 * <p>It reads the Limelight's JSON results, since they are the one output that has each AprilTag's
 * ID with its corners. GTSAMLocalizer uses the corners; the template's estimator uses the MegaTag
 * poses in the same results.
 *
 * <h2>Setup</h2>
 *
 * <ol>
 *   <li><b>In the web interface, for every pipeline you use:</b> an AprilTag pipeline, with the
 *       JSON results and the corners turned on in the Output tab. Both can be off. Without the JSON
 *       the camera shows as disconnected; without the corners this reports a warning.
 *   <li><b>In the web interface, once:</b> the camera's pose on the robot, which the MegaTag poses
 *       are made with. Set the same pose as {@code robotToCamera} in {@link VisionConstants}, which
 *       GTSAMLocalizer uses. The web interface has its own axes and signs, not WPILib's.
 *   <li><b>Calibrate the camera</b> at the resolution the pipeline runs at, download the
 *       calibration file, and save it in the robot project as {@code
 *       src/main/deploy/limelight/<name>.cal}, where {@code <name>} is the Limelight's name. The
 *       robot program reads it once, when it starts, so deploy again after calibrating. Without the
 *       file GTSAMLocalizer does not use the camera; the MegaTag poses still work.
 *   <li><b>In {@code RobotContainer}:</b> create {@code new VisionIOLimelight("limelight",
 *       drive::getRotation)} in place of a {@link VisionIOPhotonVision}.
 * </ol>
 *
 * <h2>What is not certain</h2>
 *
 * <ul>
 *   <li><b>The corners' order.</b> Taken as bottom left, bottom right, top right, top left of the
 *       tag, which is GTSAMLocalizer's order. Limelight does not document it. It is the order in
 *       published results of two Limelights, one of them mounted upside down, and the order of the
 *       AprilTag library, which their pipeline names as its detector. Another detector or
 *       LimelightOS version may differ.
 *   <li><b>The corners' pixels.</b> Taken as pixels of the whole raw image, with the lens's
 *       distortion still in them, at the calibration's resolution. This is the least certain one:
 *       it fits those results better than corrected pixels do, but only by a fraction of a pixel.
 *       Other resolutions were not checked.
 *   <li><b>The calibration file's format.</b> Not documented; read as in calibration files teams
 *       published. Its five distortion coefficients are {k1, k2, p1, p2, k3}, as Limelight
 *       documents.
 *   <li><b>The capture time.</b> The time NetworkTables gives the results, less the Limelight's
 *       capture and pipeline latency, as in Limelight's own library. The time the results take to
 *       be written is not in it. {@code timeOffsetSeconds} in the camera's config corrects a
 *       constant error, and the localizer can learn it.
 *   <li><b>Every frame.</b> This reads every result that arrives. Limelight does not say whether it
 *       publishes one for each frame.
 * </ul>
 *
 * <p><b>To check the order and the pixels:</b> put an upright tag in front of the camera and look
 * at {@code FrameTagCorners} in the log. With x to the right and y down, the first corner must be
 * the tag's bottom left and the second its bottom right. Then drive slowly near known tags: a wrong
 * order or wrong pixels show up as this camera's frames being rejected ({@code
 * REJECTED_CHI_SQUARE}).
 */
public class VisionIOLimelight implements VisionIO {
  private static final int CORNER_VALUES_PER_TAG = 8;
  private static final double CONNECTION_TIMEOUT_MICROSECONDS = 250_000;

  private final NetworkTableInstance instance;
  private final String name;
  private final Supplier<Rotation2d> rotationSupplier;
  private final DoubleArrayPublisher orientationPublisher;
  private final StringSubscriber resultsSubscriber;
  private final ObjectMapper mapper = new ObjectMapper();
  private double[] cameraMatrix = new double[0];
  private double[] distortionCoefficients = new double[0];
  private boolean hasReportedMissingCorners = false;
  private boolean hasReportedUnreadableResults = false;

  /**
   * Creates a new VisionIOLimelight, with the calibration in the deploy directory's {@code
   * limelight/<name>.cal}.
   *
   * @param name The configured name of the Limelight.
   * @param rotationSupplier Supplier for the current estimated rotation, used for MegaTag 2.
   */
  public VisionIOLimelight(String name, Supplier<Rotation2d> rotationSupplier) {
    this(
        NetworkTableInstance.getDefault(),
        name,
        rotationSupplier,
        Filesystem.getDeployDirectory().toPath().resolve("limelight").resolve(name + ".cal"));
  }

  VisionIOLimelight(
      NetworkTableInstance instance,
      String name,
      Supplier<Rotation2d> rotationSupplier,
      Path calibrationPath) {
    this.instance = instance;
    this.name = name;
    this.rotationSupplier = rotationSupplier;
    NetworkTable table = instance.getTable(name);
    orientationPublisher = table.getDoubleArrayTopic("robot_orientation_set").publish();
    // Every value and not only the newest, so no frame is lost between two loops
    resultsSubscriber = table.getStringTopic("json").subscribe("", PubSubOption.sendAll(true));
    readCalibration(calibrationPath);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    inputs.connected =
        resultsSubscriber.getLastChange() != 0
            && RobotController.getFPGATime() - resultsSubscriber.getLastChange()
                < CONNECTION_TIMEOUT_MICROSECONDS;

    // Update orientation for MegaTag 2
    orientationPublisher.accept(
        new double[] {rotationSupplier.get().getDegrees(), 0.0, 0.0, 0.0, 0.0, 0.0});
    instance.flush(); // Increases network traffic but recommended by Limelight

    Set<Integer> tagIds = new TreeSet<>();
    List<PoseObservation> poseObservations = new ArrayList<>();
    List<Double> frameTimestamps = new ArrayList<>();
    List<Integer> frameTagCounts = new ArrayList<>();
    List<Integer> frameTagIds = new ArrayList<>();
    List<Double> frameTagCorners = new ArrayList<>();
    for (TimestampedString sample : resultsSubscriber.readQueue()) {
      JsonNode results = parseResults(sample.value);
      if (results == null) {
        continue;
      }
      double latencyMilliseconds =
          results.path("tl").asDouble(0.0) + results.path("cl").asDouble(0.0);
      double timestamp = sample.timestamp * 1.0e-6 - latencyMilliseconds * 1.0e-3;
      JsonNode tags = results.path("Fiducial");

      // For GTSAMLocalizer: the frame's raw tag corners
      int frameTagCount = 0;
      for (JsonNode tag : tags) {
        tagIds.add(tag.path("fID").asInt());
        List<Double> corners = readNumbers(tag.path("pts"));
        if (corners.size() != CORNER_VALUES_PER_TAG) {
          reportMissingCorners();
          continue;
        }
        frameTagIds.add(tag.path("fID").asInt());
        frameTagCorners.addAll(corners);
        frameTagCount++;
      }
      if (frameTagCount > 0) {
        frameTimestamps.add(timestamp);
        frameTagCounts.add(frameTagCount);
      }

      inputs.latestTargetObservation =
          new TargetObservation(
              Rotation2d.fromDegrees(results.path("tx").asDouble(0.0)),
              Rotation2d.fromDegrees(results.path("ty").asDouble(0.0)));

      // MegaTag 1, from the tags alone. The ambiguity is not applicable for multitag.
      addPoseObservation(
          poseObservations,
          results,
          "botpose_wpiblue",
          timestamp,
          findLargestAmbiguity(tags),
          PoseObservationType.MEGATAG_1);
      // MegaTag 2, which takes the robot's rotation. It is already disambiguated.
      addPoseObservation(
          poseObservations,
          results,
          "botpose_orb_wpiblue",
          timestamp,
          0.0,
          PoseObservationType.MEGATAG_2);
    }

    inputs.poseObservations = poseObservations.toArray(new PoseObservation[0]);
    inputs.tagIds = tagIds.stream().mapToInt(Integer::intValue).toArray();
    inputs.frameTimestamps = frameTimestamps.stream().mapToDouble(Double::doubleValue).toArray();
    inputs.frameTagCounts = frameTagCounts.stream().mapToInt(Integer::intValue).toArray();
    inputs.frameTagIds = frameTagIds.stream().mapToInt(Integer::intValue).toArray();
    inputs.frameTagCorners = frameTagCorners.stream().mapToDouble(Double::doubleValue).toArray();
    inputs.cameraMatrix = cameraMatrix;
    inputs.distortionCoefficients = distortionCoefficients;
  }

  /**
   * Returns the largest ambiguity of the listed tags. The results do not say which of them gave the
   * pose, and not every one listed did. A tag without an ambiguity, which older LimelightOS versions
   * do not give, counts as fully ambiguous.
   */
  private static double findLargestAmbiguity(JsonNode tags) {
    double largestAmbiguity = tags.isEmpty() ? 1.0 : 0.0;
    for (JsonNode tag : tags) {
      largestAmbiguity = Math.max(largestAmbiguity, tag.path("ambig").asDouble(1.0));
    }
    return largestAmbiguity;
  }

  private static void addPoseObservation(
      List<PoseObservation> poseObservations,
      JsonNode results,
      String poseField,
      double timestamp,
      double ambiguity,
      PoseObservationType type) {
    int tagCount = results.path("botpose_tagcount").asInt(0);
    List<Double> pose = readNumbers(results.path(poseField));
    // Six zeros are no pose: a robot is never flat on the field's corner
    if (tagCount == 0
        || pose.size() < 6
        || pose.subList(0, 6).stream().allMatch(value -> value == 0)) {
      return;
    }
    poseObservations.add(
        new PoseObservation(
            timestamp,
            new Pose3d(
                pose.get(0),
                pose.get(1),
                pose.get(2),
                new Rotation3d(
                    Units.degreesToRadians(pose.get(3)),
                    Units.degreesToRadians(pose.get(4)),
                    Units.degreesToRadians(pose.get(5)))),
            ambiguity,
            tagCount,
            results.path("botpose_avgdist").asDouble(0.0),
            type));
  }

  /** Returns the results object, or null when the text is not one. */
  private JsonNode parseResults(String text) {
    if (text.isEmpty()) {
      return null;
    }
    try {
      JsonNode root = mapper.readTree(text);
      // Older LimelightOS versions put everything inside "Results"
      return root.has("Results") ? root.get("Results") : root;
    } catch (IOException exception) {
      if (!hasReportedUnreadableResults) {
        hasReportedUnreadableResults = true;
        DriverStation.reportWarning(
            "The JSON results of " + name + " cannot be read: " + exception.getMessage(), false);
      }
      return null;
    }
  }

  /**
   * Reads the calibration file: the camera matrix row by row, and the distortion coefficients {k1,
   * k2, p1, p2, k3}, with zeros added up to the 8 GTSAMLocalizer takes.
   */
  private void readCalibration(Path path) {
    if (!Files.exists(path)) {
      DriverStation.reportWarning(
          "No calibration of " + name + " at " + path + ": GTSAMLocalizer will not use it", false);
      return;
    }
    try {
      JsonNode root = mapper.readTree(Files.readString(path));
      JsonNode calibration = root.has("CALIBRATION_RESULT") ? root.get("CALIBRATION_RESULT") : root;
      List<Double> matrix = readNumbers(calibration.path("INTRINSICS_MATRIX"));
      List<Double> distortion = readNumbers(calibration.path("DISTORTION_COEFFICIENTS"));
      if (matrix.size() != 9 || distortion.size() != 5) {
        throw new IOException(
            "expected 9 values in INTRINSICS_MATRIX and 5 in DISTORTION_COEFFICIENTS, not "
                + matrix.size()
                + " and "
                + distortion.size());
      }
      cameraMatrix = matrix.stream().mapToDouble(Double::doubleValue).toArray();
      distortionCoefficients = new double[8];
      for (int i = 0; i < distortion.size(); i++) {
        distortionCoefficients[i] = distortion.get(i);
      }
    } catch (IOException exception) {
      DriverStation.reportError(
          "The calibration of " + name + " cannot be read: " + exception.getMessage(), false);
    }
  }

  private void reportMissingCorners() {
    if (hasReportedMissingCorners) {
      return;
    }
    hasReportedMissingCorners = true;
    DriverStation.reportWarning(
        "A tag from "
            + name
            + " has no corners, so GTSAMLocalizer cannot use it: turn the corners on in the"
            + " pipeline's Output tab",
        false);
  }

  /** Reads an array's numbers, those of arrays inside it included: corners come as pairs. */
  private static List<Double> readNumbers(JsonNode node) {
    List<Double> numbers = new ArrayList<>();
    for (JsonNode element : node) {
      if (element.isArray()) {
        numbers.addAll(readNumbers(element));
      } else {
        numbers.add(element.asDouble());
      }
    }
    return numbers;
  }
}
