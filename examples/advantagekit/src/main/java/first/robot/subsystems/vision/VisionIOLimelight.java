// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD license
// that can be found in the AdvantageKit-License.md file
// at the root directory of this project.

package first.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;
import org.wpilib.drivers.vision.limelight.CameraIntrinsics;
import org.wpilib.drivers.vision.limelight.Limelight;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;

/**
 * IO implementation for a Limelight that runs its own software (LimelightOS), and for the cameras
 * on Systemcore's USB ports.
 *
 * <p><b>This has never run with a real Limelight.</b> WPILib's Limelight driver gives everything
 * the localizer needs, but does not document all of it. What is not certain is listed below; check
 * it on your Limelight before you trust the pose. A Limelight that runs PhotonVision needs none of
 * this: use {@link VisionIOPhotonVision}.
 *
 * <p>GTSAMLocalizer uses each AprilTag's corners; the template's estimator uses the MegaTag poses
 * in the same results.
 *
 * <h2>Setup</h2>
 *
 * <ol>
 *   <li><b>In the web interface, for every pipeline you use:</b> an AprilTag pipeline, with the
 *       corners turned on in the Output tab. Without them this reports a warning, and
 *       GTSAMLocalizer does not use the camera's tags; the MegaTag poses still work.
 *   <li><b>In the web interface, once:</b> calibrate the camera. The Limelight sends its
 *       calibration with every result, and without one of your own it sends a default, which is
 *       less accurate.
 *   <li><b>In {@code RobotContainer}:</b> create {@code new VisionIOLimelight(camera0Name,
 *       robotToCamera0, drive::getRotation)} in place of a {@link VisionIOPhotonVision}. It sends
 *       the camera's pose on the robot to the Limelight, so the web interface does not need it.
 * </ol>
 *
 * <h2>What is not certain</h2>
 *
 * <ul>
 *   <li><b>The corners' order.</b> Taken as bottom left, bottom right, top right, top left of the
 *       tag, which is GTSAMLocalizer's order. Limelight does not document it. It is the order in
 *       results that teams published before 2027 from two Limelights, one of them mounted upside
 *       down, and the order of the AprilTag library, which their pipeline names as its detector.
 *       Another detector or LimelightOS version may differ.
 *   <li><b>The corners' pixels.</b> Taken as pixels of the raw image at the pipeline's resolution,
 *       which is the one the driver gives the calibration for, with the lens's distortion still in
 *       them. That the distortion is in them is the least certain one: it fits those results better
 *       than corrected pixels do, but only by a fraction of a pixel.
 *   <li><b>The capture time.</b> The time NetworkTables gives the results, less the Limelight's
 *       capture and pipeline latency, as in the driver. The time the results take to be written is
 *       not in it. {@code timeOffsetSeconds} in the camera's config corrects a constant error, and
 *       the localizer can learn it.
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
  private static final int CORNERS_PER_TAG = 4;
  private static final int CAMERA_MATRIX_VALUES = 9;
  private static final int DISTORTION_COEFFICIENTS = 8;

  private final Limelight camera;
  private final String name;
  private final Supplier<Rotation2d> rotationSupplier;
  private double[] cameraMatrix = new double[0];
  private double[] distortionCoefficients = new double[0];
  private boolean hasReportedMissingCorners = false;

  /**
   * Creates a new VisionIOLimelight.
   *
   * @param name The configured name of the Limelight (or {@link Limelight#SYSTEMCORE_USB0}, etc.).
   * @param robotToCamera The 3D position of the camera relative to the robot.
   * @param rotationSupplier Supplier for the current estimated rotation, used for MegaTag 2.
   */
  public VisionIOLimelight(
      String name, Transform3d robotToCamera, Supplier<Rotation2d> rotationSupplier) {
    camera =
        new Limelight(
            name, new Pose3d(robotToCamera.getTranslation(), robotToCamera.getRotation()));
    this.name = name;
    this.rotationSupplier = rotationSupplier;
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    // Update orientation for MegaTag 2
    camera.setRobotOrientation(rotationSupplier.get().getDegrees());

    // Read all unread frames atomically
    var resultsQueue = camera.readResultsQueue();
    inputs.connected = camera.isConnected();

    Set<Integer> tagIds = new HashSet<>();
    List<PoseObservation> poseObservations = new LinkedList<>();
    List<Double> frameTimestamps = new ArrayList<>();
    List<Integer> frameTagCounts = new ArrayList<>();
    List<Integer> frameTagIds = new ArrayList<>();
    List<Double> frameTagCorners = new ArrayList<>();
    for (var results : resultsQueue) {
      // Update latest target observation
      if (results.valid) {
        inputs.latestTargetObservation =
            new TargetObservation(
                Rotation2d.fromDegrees(results.txDegrees),
                Rotation2d.fromDegrees(results.tyDegrees));
      } else {
        inputs.latestTargetObservation = new TargetObservation(Rotation2d.ZERO, Rotation2d.ZERO);
      }

      // Compute latency-compensated capture timestamp
      double timestamp =
          results.receiveTimestampSeconds
              - (results.captureLatencyMillis + results.targetingLatencyMillis) / 1000.0;

      // For GTSAMLocalizer: the calibration, and the frame's raw tag corners
      updateCalibration(results.intrinsics);
      int frameTagCount = 0;
      for (var fiducial : results.fiducialTargets) {
        if (!hasEveryCorner(fiducial.corners)) {
          reportMissingCorners();
          continue;
        }
        frameTagIds.add(fiducial.fiducialId);
        for (double[] corner : fiducial.corners) {
          frameTagCorners.add(corner[0]);
          frameTagCorners.add(corner[1]);
        }
        frameTagCount++;
      }
      if (frameTagCount > 0) {
        frameTimestamps.add(timestamp);
        frameTagCounts.add(frameTagCount);
      }

      // Collect fielded tag IDs and single-tag ambiguity
      int fieldedTagCount = 0;
      double singleTagAmbiguity = 0.0;
      for (var fiducial : results.fiducialTargets) {
        if (fiducial.fielded) {
          tagIds.add(fiducial.fiducialId);
          if (fieldedTagCount == 0) {
            singleTagAmbiguity = fiducial.ambiguity;
          }
          fieldedTagCount++;
        }
      }
      if (fieldedTagCount == 0) {
        continue;
      }

      // Add MegaTag 1 observation
      if (!results.robotPoseMT1.equals(Pose3d.ZERO)) {
        poseObservations.add(
            new PoseObservation(
                timestamp,
                results.robotPoseMT1,
                fieldedTagCount == 1 ? singleTagAmbiguity : 0.0,
                fieldedTagCount,
                results.avgTagDistanceMeters,
                PoseObservationType.MEGATAG_1));
      }

      // Add MegaTag 2 observation
      if (!results.robotPoseMT2.equals(Pose3d.ZERO)) {
        poseObservations.add(
            new PoseObservation(
                timestamp,
                results.robotPoseMT2,
                0.0, // Already disambiguated
                fieldedTagCount,
                results.avgTagDistanceMeters,
                PoseObservationType.MEGATAG_2));
      }
    }

    // Save pose observations to inputs object
    inputs.poseObservations = new PoseObservation[poseObservations.size()];
    for (int i = 0; i < poseObservations.size(); i++) {
      inputs.poseObservations[i] = poseObservations.get(i);
    }

    // Save tag IDs to inputs object
    inputs.tagIds = new int[tagIds.size()];
    int i = 0;
    for (int id : tagIds) {
      inputs.tagIds[i++] = id;
    }

    // For GTSAMLocalizer: the frames and the calibration
    inputs.frameTimestamps = frameTimestamps.stream().mapToDouble(Double::doubleValue).toArray();
    inputs.frameTagCounts = frameTagCounts.stream().mapToInt(Integer::intValue).toArray();
    inputs.frameTagIds = frameTagIds.stream().mapToInt(Integer::intValue).toArray();
    inputs.frameTagCorners = frameTagCorners.stream().mapToDouble(Double::doubleValue).toArray();
    inputs.cameraMatrix = cameraMatrix;
    inputs.distortionCoefficients = distortionCoefficients;
  }

  /**
   * Keeps the calibration a result came with. Its distortion coefficients are OpenCV's, {k1, k2,
   * p1, p2, k3, ...}, with zeros added up to the 8 GTSAMLocalizer takes.
   */
  private void updateCalibration(CameraIntrinsics intrinsics) {
    if (intrinsics.cameraMatrix.length != CAMERA_MATRIX_VALUES
        || intrinsics.cameraMatrix[0] <= 0
        || intrinsics.distortionCoefficients.length > DISTORTION_COEFFICIENTS) {
      return;
    }
    cameraMatrix = intrinsics.cameraMatrix;
    distortionCoefficients =
        Arrays.copyOf(intrinsics.distortionCoefficients, DISTORTION_COEFFICIENTS);
  }

  private static boolean hasEveryCorner(double[][] corners) {
    return corners.length == CORNERS_PER_TAG
        && Arrays.stream(corners).allMatch(corner -> corner.length == 2);
  }

  private void reportMissingCorners() {
    if (hasReportedMissingCorners) {
      return;
    }
    hasReportedMissingCorners = true;
    DriverStationErrors.reportWarning(
        "A tag from "
            + name
            + " has no corners, so GTSAMLocalizer cannot use it: turn the corners on in the"
            + " pipeline's Output tab",
        false);
  }
}
