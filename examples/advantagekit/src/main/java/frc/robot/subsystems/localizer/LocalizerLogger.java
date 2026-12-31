package frc.robot.subsystems.localizer;

import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.QuantityEstimate;
import com.levyishai.gtsamlocalizer.result.QuantityKind;
import com.levyishai.gtsamlocalizer.runner.FallbackDecision;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

/** Logs what the localizer decided and what the logged status does not show at a glance. */
class LocalizerLogger {
  private LocalizerLogger() {}

  static void log(
      Localizer localizer,
      FallbackDecision decision,
      Optional<Pose2d> newestPose,
      GTSAMLocalizerResult latestResult) {
    Logger.recordOutput("Localizer/IsUsingLocalizer", localizer.getUsablePose().isPresent());
    Logger.recordOutput("Localizer/FallbackReason", decision.reason().name());
    Logger.recordOutput("Localizer/IsWaitingForCameraCalibration", !localizer.hasStarted());
    Logger.recordOutput("Localizer/WasCollisionDetected", localizer.wasCollisionDetected());
    newestPose.ifPresent(pose -> Logger.recordOutput("Localizer/Pose", pose));
    if (latestResult != null) {
      logResult(latestResult);
    }
  }

  private static void logResult(GTSAMLocalizerResult latestResult) {
    Logger.recordOutput("Localizer/Health", latestResult.health().name());
    if (latestResult.hasPose()) {
      Logger.recordOutput(
          "Localizer/PositionStandardDeviationsMeters",
          new double[] {
            latestResult.fieldXStandardDeviationMeters(),
            latestResult.fieldYStandardDeviationMeters()
          });
    }
    latestResult.estimationReport().ifPresent(LocalizerLogger::logLearnedTags);
  }

  /**
   * Logs the tag poses the localizer is learning, for AdvantageScope's 3D field, with their IDs and
   * how far each has moved from where it started. A result carries a report only once per report
   * interval, and a logged output keeps its value in between.
   */
  private static void logLearnedTags(EstimationReport report) {
    final List<QuantityEstimate> tags =
        report.quantities().stream()
            .filter(quantity -> quantity.kind() == QuantityKind.TAG_POSE)
            .toList();
    if (tags.isEmpty()) {
      return;
    }
    final Pose3d[] tagPoses = new Pose3d[tags.size()];
    final int[] tagIds = new int[tags.size()];
    final double[] tagShiftsMeters = new double[tags.size()];
    for (int tag = 0; tag < tags.size(); tag++) {
      tagPoses[tag] = toPose3d(tags.get(tag).value());
      tagIds[tag] = tags.get(tag).id();
      tagShiftsMeters[tag] =
          tagPoses[tag]
              .getTranslation()
              .getDistance(toPose3d(tags.get(tag).startValue()).getTranslation());
    }
    Logger.recordOutput("Localizer/Map/TagPoses", tagPoses);
    Logger.recordOutput("Localizer/Map/TagIds", tagIds);
    Logger.recordOutput("Localizer/Map/TagShiftsMeters", tagShiftsMeters);
  }

  /** A tag pose estimate's values are x, y and z in meters, then roll, pitch and yaw in radians. */
  private static Pose3d toPose3d(List<Double> pose) {
    return new Pose3d(
        pose.get(0),
        pose.get(1),
        pose.get(2),
        new Rotation3d(pose.get(3), pose.get(4), pose.get(5)));
  }
}
