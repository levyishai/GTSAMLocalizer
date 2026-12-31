// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

public class VisionConstants {
  // AprilTag layout
  // (GTSAMLocalizer: a learned one, gtsamcalibrator's layout.json or the one the dashboard's save
  // button writes, when it was copied to src/main/deploy/gtsam/layout.json)
  public static AprilTagFieldLayout aprilTagLayout = loadLayout();

  // Camera names, must match names configured on coprocessor
  public static String camera0Name = "camera_0";
  public static String camera1Name = "camera_1";

  // Robot to camera transforms
  // (GTSAMLocalizer uses them for a Limelight too; its web UI needs the same pose, for MegaTag)
  public static Transform3d robotToCamera0 =
      new Transform3d(0.2, 0.0, 0.2, new Rotation3d(0.0, -0.4, 0.0));
  public static Transform3d robotToCamera1 =
      new Transform3d(-0.2, 0.0, 0.2, new Rotation3d(0.0, -0.4, Math.PI));

  // GTSAMLocalizer: how much later each camera's frames were really taken than their timestamps
  // say, in seconds, as gtsamcalibrator measures it
  public static double timeOffsetSeconds0 = 0.0;
  public static double timeOffsetSeconds1 = 0.0;

  // Basic filtering thresholds
  public static double maxAmbiguity = 0.3;
  public static double maxZError = 0.75;

  // Standard deviation baselines, for 1 meter distance and 1 tag
  // (Adjusted automatically based on distance and # of tags)
  public static double linearStdDevBaseline = 0.02; // Meters
  public static double angularStdDevBaseline = 0.06; // Radians

  // Standard deviation multipliers for each camera
  // (Adjust to trust some cameras more than others)
  public static double[] cameraStdDevFactors =
      new double[] {
        1.0, // Camera 0
        1.0 // Camera 1
      };

  // Multipliers to apply for MegaTag 2 observations
  public static double linearStdDevMegatag2Factor = 0.5; // More stable than full 3D solve
  public static double angularStdDevMegatag2Factor =
      Double.POSITIVE_INFINITY; // No rotation data available

  private static AprilTagFieldLayout loadLayout() {
    final Path learnedLayoutPath =
        Filesystem.getDeployDirectory().toPath().resolve("gtsam").resolve("layout.json");
    if (Files.exists(learnedLayoutPath)) {
      try {
        return new AprilTagFieldLayout(learnedLayoutPath);
      } catch (IOException exception) {
        DriverStation.reportWarning(
            "The learned layout cannot be read, so the official one is used: " + exception, false);
      }
    }
    return AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
  }
}
