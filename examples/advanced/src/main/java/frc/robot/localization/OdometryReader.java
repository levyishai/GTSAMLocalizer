package frc.robot.localization;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.levyishai.gtsamlocalizer.GTSAMOdometryStepBuilder;
import com.levyishai.gtsamlocalizer.OdometryStep;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.Drivetrain;

import java.util.ArrayList;
import java.util.List;
import java.util.Queue;
import java.util.concurrent.ConcurrentLinkedQueue;

/**
 * Turns the drivetrain's odometry into steps for the localizer, at the full rate of the drivetrain's odometry thread, and hands them to the
 * main loop. The gyro's pitch, roll and acceleration go with them, which let the step builder flag collisions and tipping.
 */
class OdometryReader {
    private final GTSAMOdometryStepBuilder stepBuilder;
    private final StatusSignal<Angle> pitch, roll;
    private final StatusSignal<LinearAcceleration> accelerationX, accelerationY;
    /** The steps the odometry thread made since the main loop last took them. */
    private final Queue<OdometryStep> steps = new ConcurrentLinkedQueue<>();
    /**
     * The FPGA clock minus Phoenix's clock, which the drivetrain's timestamps use. It is read once per loop on the main thread, so a
     * thread switch between the two clock reads can never move one odometry sample's time alone.
     */
    private volatile double fpgaMinusPhoenixSeconds;

    /**
     * @param drivetrain the drivetrain, whose telemetry callback this takes over
     */
    OdometryReader(Drivetrain drivetrain) {
        stepBuilder = new GTSAMOdometryStepBuilder(drivetrain.getModuleLocations(), LocalizationConstants.ODOMETRY_STEP_CONFIG);
        // Copies of the Pigeon's signals, since they are refreshed on the odometry thread, and sent at the odometry rate, so a short
        // collision is not missed between updates.
        final Pigeon2 gyro = drivetrain.getPigeon2();
        pitch = gyro.getPitch().clone();
        roll = gyro.getRoll().clone();
        accelerationX = gyro.getAccelerationX().clone();
        accelerationY = gyro.getAccelerationY().clone();
        BaseStatusSignal.setUpdateFrequencyForAll(drivetrain.getOdometryFrequency(), pitch, roll, accelerationX, accelerationY);
        updateClockDifference();
        drivetrain.registerTelemetry(this::addSample);
    }

    /**
     * Reads both clocks again. Call it once per robot loop.
     */
    void updateClockDifference() {
        fpgaMinusPhoenixSeconds = Timer.getFPGATimestamp() - Utils.getCurrentTimeSeconds();
    }

    /**
     * @return the steps since the previous call, in order
     */
    List<OdometryStep> takeSteps() {
        final List<OdometryStep> takenSteps = new ArrayList<>();
        for (OdometryStep step = steps.poll(); step != null; step = steps.poll())
            takenSteps.add(step);
        return takenSteps;
    }

    /**
     * @return a time of the drivetrain's, on the FPGA clock, which the localizer takes every time on and PhotonVision's capture times use
     */
    double toFPGATimeSeconds(double phoenixTimeSeconds) {
        return phoenixTimeSeconds + fpgaMinusPhoenixSeconds;
    }

    /**
     * Runs on the drivetrain's odometry thread.
     */
    private void addSample(SwerveDriveState state) {
        BaseStatusSignal.refreshAll(pitch, roll, accelerationX, accelerationY);
        steps.addAll(stepBuilder.addSamples(
                new SwerveModulePosition[][]{state.ModulePositions},
                new Rotation2d[]{state.RawHeading},
                new double[]{toFPGATimeSeconds(state.Timestamp)},
                new double[]{pitch.getValueAsDouble()},
                new double[]{roll.getValueAsDouble()},
                new double[]{getHorizontalAccelerationG()}
        ));
    }

    private double getHorizontalAccelerationG() {
        return Math.hypot(accelerationX.getValueAsDouble(), accelerationY.getValueAsDouble());
    }
}
