package frc.robot.localization;

import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.result.QuantityKind;
import com.levyishai.gtsamlocalizer.runner.FaultCode;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import java.util.List;
import java.util.Optional;

/**
 * Publishes what the localizer says, for the dashboard and AdvantageScope.
 */
class LocalizationDashboard {
    private final Field2d field = new Field2d();
    private final StructPublisher<Pose2d> posePublisher =
            NetworkTableInstance.getDefault().getStructTopic("Localization/Pose", Pose2d.struct).publish();
    private final StructArrayPublisher<Pose3d> learnedTagPosesPublisher =
            NetworkTableInstance.getDefault().getStructArrayTopic("Localization/LearnedTagPoses", Pose3d.struct).publish();

    LocalizationDashboard() {
        SmartDashboard.putData("Localization/Field", field);
    }

    void publish(Optional<Pose2d> pose, Health health, FaultCode faultCode) {
        pose.ifPresent(field::setRobotPose);
        pose.ifPresent(posePublisher::set);
        SmartDashboard.putString("Localization/Health", health.name());
        SmartDashboard.putString("Localization/Fault", faultCode.name());
    }

    /**
     * Publishes the tag poses the localizer is learning, for AdvantageScope's 3D field. A result carries a report only once per report
     * interval, and the published poses stay in between.
     */
    void publishLearnedTags(GTSAMLocalizerResult result) {
        result.estimationReport().map(LocalizationDashboard::getTagPoses).filter(tagPoses -> tagPoses.length > 0).ifPresent(learnedTagPosesPublisher::set);
    }

    private static Pose3d[] getTagPoses(EstimationReport report) {
        return report.quantities().stream()
                .filter(quantity -> quantity.kind() == QuantityKind.TAG_POSE)
                .map(quantity -> toPose3d(quantity.value()))
                .toArray(Pose3d[]::new);
    }

    /**
     * @param pose a tag pose estimate's values: x, y and z in meters, then roll, pitch and yaw in radians
     */
    private static Pose3d toPose3d(List<Double> pose) {
        return new Pose3d(pose.get(0), pose.get(1), pose.get(2), new Rotation3d(pose.get(3), pose.get(4), pose.get(5)));
    }
}
