package frc.robot.simulation;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import frc.robot.localization.LocalizationCamera;
import frc.robot.localization.LocalizationConstants;
import frc.robot.subsystems.Drivetrain;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;

/**
 * The simulated world the cameras see: PhotonLib's camera simulation, rendering the field's tags from where the robot really is.
 * <p>
 * Phoenix's drivetrain simulation has no wheel slip, so its odometry would be exactly right, and vision would have nothing to correct. Here
 * the robot really drives {@link #TRUE_DISTANCE_PER_WHEEL_DISTANCE} times as far as its wheels report, as with a wheel radius measured 2%
 * small: the true pose is integrated from the same wheels with that scale, and the odometry the robot code sees drifts from it.
 */
public class VisionSimulation {
    private static final double TRUE_DISTANCE_PER_WHEEL_DISTANCE = 1.02;
    private static final int IMAGE_WIDTH_PIXELS = 1280, IMAGE_HEIGHT_PIXELS = 800;
    private static final Rotation2d DIAGONAL_FIELD_OF_VIEW = Rotation2d.fromDegrees(80);
    private static final double MAXIMUM_TAG_DISTANCE_METERS = 6;

    private final Drivetrain drivetrain;
    private final VisionSystemSim visionSystem = new VisionSystemSim("main");
    private final SwerveDriveOdometry trueOdometry;
    private final StructPublisher<Pose2d> truePosePublisher =
            NetworkTableInstance.getDefault().getStructTopic("Localization/TruePose", Pose2d.struct).publish();

    /**
     * @param drivetrain the simulated drivetrain
     */
    public VisionSimulation(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
        final SwerveDriveState state = drivetrain.getState();
        this.trueOdometry = new SwerveDriveOdometry(drivetrain.getKinematics(), state.RawHeading, scale(state.ModulePositions), state.Pose);
        visionSystem.addAprilTags(LocalizationConstants.FIELD_LAYOUT);
        for (LocalizationCamera camera : LocalizationConstants.CAMERAS)
            visionSystem.addCamera(createCameraSimulation(camera), camera.getRobotToCamera());
    }

    /**
     * Places the robot: the true pose becomes the given one.
     *
     * @param pose where the robot is now
     */
    public void resetTruePose(Pose2d pose) {
        final SwerveDriveState state = drivetrain.getState();
        trueOdometry.resetPosition(state.RawHeading, scale(state.ModulePositions), pose);
    }

    /**
     * Moves the true pose by the wheels since the previous call, and renders the cameras' frames from it. Call it every simulation loop.
     */
    public void update() {
        final SwerveDriveState state = drivetrain.getState();
        trueOdometry.update(state.RawHeading, scale(state.ModulePositions));
        visionSystem.update(getTruePose());
        truePosePublisher.set(getTruePose());
    }

    public Pose2d getTruePose() {
        return trueOdometry.getPoseMeters();
    }

    private static PhotonCameraSim createCameraSimulation(LocalizationCamera camera) {
        final SimCameraProperties properties = new SimCameraProperties()
                .setCalibration(IMAGE_WIDTH_PIXELS, IMAGE_HEIGHT_PIXELS, DIAGONAL_FIELD_OF_VIEW)
                .setCalibError(0.3, 0.1)
                .setFPS(30)
                .setAvgLatencyMs(35)
                .setLatencyStdDevMs(5);
        // With the layout, the simulated camera also makes PhotonVision's multi-tag pose solve.
        final PhotonCameraSim cameraSimulation = new PhotonCameraSim(camera.getPhotonCamera(), properties, LocalizationConstants.FIELD_LAYOUT);
        cameraSimulation.setMaxSightRange(MAXIMUM_TAG_DISTANCE_METERS);
        cameraSimulation.enableRawStream(false);
        cameraSimulation.enableProcessedStream(false);
        return cameraSimulation;
    }

    private static SwerveModulePosition[] scale(SwerveModulePosition[] wheelPositions) {
        final SwerveModulePosition[] truePositions = new SwerveModulePosition[wheelPositions.length];
        for (int i = 0; i < wheelPositions.length; i++)
            truePositions[i] = new SwerveModulePosition(wheelPositions[i].distanceMeters * TRUE_DISTANCE_PER_WHEEL_DISTANCE, wheelPositions[i].angle);
        return truePositions;
    }
}
