// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD license
// that can be found in the AdvantageKit-License.md file
// at the root directory of this project.

package first.robot.subsystems.vision;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.GenerateBlank;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;

@GenerateBlank
public interface VisionIO {
  @AutoLog
  public static class VisionIOInputs {
    public boolean connected = false;
    public TargetObservation latestTargetObservation =
        new TargetObservation(Rotation2d.ZERO, Rotation2d.ZERO);
    public PoseObservation[] poseObservations = new PoseObservation[0];
    public int[] tagIds = new int[0];

    // For GTSAMLocalizer: every frame's raw tag corners, flattened into arrays so AdvantageKit
    // logs them, and the camera's calibration.
    /** Each frame's capture time, in seconds of the robot's clock. */
    public double[] frameTimestamps = new double[0];

    /** How many tags each frame has. */
    public int[] frameTagCounts = new int[0];

    /** Each tag's ID, frame after frame. */
    public int[] frameTagIds = new int[0];

    /** Each tag's 4 corners {x0, y0, ..., x3, y3} in pixels, tag after tag. */
    public double[] frameTagCorners = new double[0];

    /** The camera matrix, row by row, or empty before the camera reports it. */
    public double[] cameraMatrix = new double[0];

    /** The 8 distortion coefficients, or empty before the camera reports them. */
    public double[] distortionCoefficients = new double[0];
  }

  /** Represents the angle to a simple target, not used for pose estimation. */
  public static record TargetObservation(Rotation2d tx, Rotation2d ty) {}

  /** Represents a robot pose sample used for pose estimation. */
  public static record PoseObservation(
      double timestamp,
      Pose3d pose,
      double ambiguity,
      int tagCount,
      double averageTagDistance,
      PoseObservationType type) {}

  public static enum PoseObservationType {
    MEGATAG_1,
    MEGATAG_2,
    PHOTONVISION
  }

  public void updateInputs(VisionIOInputs inputs);
}
