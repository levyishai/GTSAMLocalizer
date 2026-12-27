package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import com.levyishai.gtsamlocalizer.jni.GTSAMLocalizerJNI;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

import java.lang.ref.Cleaner;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The step builder of the native library, called once per call of {@link #addSamples}: the samples cross as one array of numbers, and
 * the steps come back as one. The native builder drops the samples that cannot be used, fits the chassis motion to the modules, and
 * applies the gyro jump and collision rules and the config's options.
 * <p>
 * Two things stay here, so that every step is the one the library's Java step builder gave, to the last bit, on every platform. The
 * cosines and sines Java already holds, in each {@link Rotation2d} and in WPILib's kinematics, are passed on instead of being calculated
 * again by another library. And a step is finished here, from the chassis twist the native builder fitted: WPILib's
 * {@link Pose2d#exp} turns the twist into the motion, and {@link OdometryStepConfig}'s formula gives its standard deviations.
 * <p>
 * The layouts of the two arrays are the native library's (SwerveStepArrays.h in the core). It is not thread-safe.
 */
final class NativeOdometryStepBuilder implements SwerveStepBuilder {
    /** Per sample: the time, the gyro's cosine and sine, its inverse's cosine and sine, the pitch, the roll and the acceleration. */
    private static final int SAMPLE_HEADER_SIZE = 8;
    /** Per module of a sample: the drive distance, and the steering angle with its cosine and sine. */
    private static final int MODULE_POSITION_SIZE = 4;
    /** Before the steps: their count, the newest step's two signals, the collision flag, and the two counts. */
    private static final int FITS_HEADER_SIZE = 6;
    /** Per step: its two times, the twist's three values, three signals, two flags and the gyro's yaw change. */
    private static final int FIT_HEADER_SIZE = 11;
    /** Per module of a step: the change of its drive distance, and its steering angle at the step's start and end. */
    private static final int MODULE_READING_SIZE = 3;
    private static final int CONFIG_FIELD_COUNT = 16;
    private static final int TWIST_SIZE = 3;
    /** Frees the native builder of a step builder that is no longer reachable. */
    private static final Cleaner CLEANER = Cleaner.create();

    private final OdometryStepConfig config;
    private final int moduleCount;
    private final long handle;
    private final double[] configValues = new double[CONFIG_FIELD_COUNT];
    private double[] sampleValues = new double[0];
    private double latestKinematicResidualMeters = 0, latestYawMismatchRadians = 0;
    private boolean wasCollisionDetected = false;
    private int droppedSampleCount = 0, gyroJumpCount = 0;

    /**
     * @param moduleLocations the swerve modules' locations relative to the robot's center, in the order of the wheel positions
     * @param config          the noise formula, the thresholds and the options, read on every call
     * @throws IllegalStateException if the native library does not create the builder; the library must be loaded
     */
    NativeOdometryStepBuilder(Translation2d[] moduleLocations, OdometryStepConfig config) {
        this.config = config;
        this.moduleCount = moduleLocations.length;
        final long createdHandle = GTSAMLocalizerJNI.createSwerveStepBuilder(flatten(moduleLocations), readForwardKinematics(moduleLocations),
                writeConfigValues(config, configValues));
        if (createdHandle == 0)
            throw new IllegalStateException("The native library did not create a swerve step builder");
        this.handle = createdHandle;
        CLEANER.register(this, () -> GTSAMLocalizerJNI.destroySwerveStepBuilder(createdHandle));
    }

    /**
     * @throws IllegalStateException if the native call fails, which leaves the native builder as it was before the call
     */
    @Override
    public List<OdometryStep> addSamples(SwerveModulePosition[][] wheelPositions, Rotation2d[] gyroRotations, double[] timestampsSeconds,
                                         double[] pitchDegrees, double[] rollDegrees, double[] horizontalAccelerationsG) {
        final int sampleCount = Math.min(wheelPositions.length, Math.min(gyroRotations.length, timestampsSeconds.length));
        if (sampleCount == 0) {
            wasCollisionDetected = false;
            return new ArrayList<>();
        }
        writeSamples(sampleCount, wheelPositions, gyroRotations, timestampsSeconds, pitchDegrees, rollDegrees, horizontalAccelerationsG);
        final double[] fits = GTSAMLocalizerJNI.fitSwerveSteps(handle, writeConfigValues(config, configValues), sampleValues, sampleCount);
        if (fits == null)
            throw new IllegalStateException("The native swerve step builder failed");
        return readSteps(fits);
    }

    @Override
    public void expectGyroJump(double timestampSeconds) {
        if (!GTSAMLocalizerJNI.expectSwerveGyroJump(handle, writeConfigValues(config, configValues), timestampSeconds))
            throw new IllegalStateException("The native swerve step builder failed");
    }

    @Override
    public double getLatestKinematicResidualMeters() {
        return latestKinematicResidualMeters;
    }

    @Override
    public double getLatestYawMismatchRadians() {
        return latestYawMismatchRadians;
    }

    @Override
    public boolean wasCollisionDetected() {
        return wasCollisionDetected;
    }

    @Override
    public int getDroppedSampleCount() {
        return droppedSampleCount;
    }

    @Override
    public int getGyroJumpCount() {
        return gyroJumpCount;
    }

    /**
     * @param values the array the values are written to
     * @return the array, with every field's value in the order the fields are declared in, which is the order the native library reads
     */
    static double[] writeConfigValues(OdometryStepConfig config, double[] values) {
        values[0] = config.translationStandardDeviationFloorMetersPerSquareRootSecond;
        values[1] = config.translationStandardDeviationPerMeter;
        values[2] = config.kinematicResidualGain;
        values[3] = config.yawMismatchGainMetersPerRadian;
        values[4] = config.rotationStandardDeviationFloorRadiansPerSquareRootSecond;
        values[5] = config.rotationStandardDeviationPerRadian;
        values[6] = config.unexpectedGyroJumpThresholdRadians;
        values[7] = config.expectedGyroJumpThresholdRadians;
        values[8] = config.expectedGyroJumpWindowSeconds;
        values[9] = config.gyroJumpRotationStandardDeviationRadians;
        values[10] = config.collisionHorizontalAccelerationThresholdG;
        values[11] = config.collisionTiltThresholdDegrees;
        values[12] = config.collisionHoldSeconds;
        values[13] = config.collisionStandardDeviationFactor;
        values[14] = config.isMidpointSteeringAngleEnabled ? 1 : 0;
        values[15] = config.moduleSlipRejectionSpeedMetersPerSecond;
        return values;
    }

    private static double[] flatten(Translation2d[] moduleLocations) {
        final double[] coordinates = new double[moduleLocations.length * 2];
        for (int i = 0; i < moduleLocations.length; i++) {
            coordinates[i * 2] = moduleLocations[i].getX();
            coordinates[i * 2 + 1] = moduleLocations[i].getY();
        }
        return coordinates;
    }

    /**
     * WPILib's kinematics fit the chassis twist to the module displacements with a matrix it keeps to itself. Its values are read here
     * by fitting a twist to one unit displacement at a time, which gives one column of the matrix exactly, so the native builder
     * multiplies by the very matrix WPILib would.
     *
     * @return the matrix as 3 rows of two values per module, row by row
     */
    private static double[] readForwardKinematics(Translation2d[] moduleLocations) {
        final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(moduleLocations);
        final Rotation2d[] axes = {new Rotation2d(1, 0), new Rotation2d(0, 1)};
        final int columnCount = moduleLocations.length * 2;
        final double[] forwardKinematics = new double[TWIST_SIZE * columnCount];
        for (int column = 0; column < columnCount; column++) {
            final SwerveModulePosition[] displacements = new SwerveModulePosition[moduleLocations.length];
            for (int module = 0; module < moduleLocations.length; module++)
                displacements[module] = new SwerveModulePosition(module == column / 2 ? 1 : 0, axes[column % 2]);
            final Twist2d twist = kinematics.toTwist2d(displacements);
            forwardKinematics[column] = twist.dx;
            forwardKinematics[columnCount + column] = twist.dy;
            forwardKinematics[2 * columnCount + column] = twist.dtheta;
        }
        return forwardKinematics;
    }

    private void writeSamples(int sampleCount, SwerveModulePosition[][] wheelPositions, Rotation2d[] gyroRotations, double[] timestampsSeconds,
                              double[] pitchDegrees, double[] rollDegrees, double[] horizontalAccelerationsG) {
        final int sampleSize = SAMPLE_HEADER_SIZE + MODULE_POSITION_SIZE * moduleCount;
        // The array only grows, so a robot loop with fewer samples than the one before it allocates nothing.
        if (sampleValues.length < sampleCount * sampleSize)
            sampleValues = new double[sampleCount * sampleSize];
        for (int i = 0; i < sampleCount; i++) {
            final int offset = i * sampleSize;
            final boolean isReadable = isReadable(wheelPositions[i], gyroRotations[i]);
            // A sample that cannot be read crosses with no time, which the native builder drops and counts like any other without one.
            sampleValues[offset] = isReadable ? timestampsSeconds[i] : Double.NaN;
            sampleValues[offset + 5] = getValue(pitchDegrees, i);
            sampleValues[offset + 6] = getValue(rollDegrees, i);
            sampleValues[offset + 7] = getValue(horizontalAccelerationsG, i);
            if (isReadable)
                writeReadings(offset, wheelPositions[i], gyroRotations[i]);
        }
    }

    private boolean isReadable(SwerveModulePosition[] wheelPositions, Rotation2d gyroRotation) {
        if (wheelPositions == null || wheelPositions.length != moduleCount || gyroRotation == null)
            return false;
        for (SwerveModulePosition position : wheelPositions) {
            if (position == null || position.angle == null)
                return false;
        }
        return true;
    }

    /**
     * The gyro's yaw change over a step is the gyro's rotation minus the one before it, which WPILib makes from the cosine and sine of
     * the earlier rotation's negated angle. They are calculated here, where WPILib would, so the native builder has the same numbers.
     */
    private void writeReadings(int offset, SwerveModulePosition[] wheelPositions, Rotation2d gyroRotation) {
        sampleValues[offset + 1] = gyroRotation.getCos();
        sampleValues[offset + 2] = gyroRotation.getSin();
        sampleValues[offset + 3] = Math.cos(-gyroRotation.getRadians());
        sampleValues[offset + 4] = Math.sin(-gyroRotation.getRadians());
        for (int module = 0; module < moduleCount; module++) {
            final int moduleOffset = offset + SAMPLE_HEADER_SIZE + module * MODULE_POSITION_SIZE;
            sampleValues[moduleOffset] = wheelPositions[module].distanceMeters;
            sampleValues[moduleOffset + 1] = wheelPositions[module].angle.getRadians();
            sampleValues[moduleOffset + 2] = wheelPositions[module].angle.getCos();
            sampleValues[moduleOffset + 3] = wheelPositions[module].angle.getSin();
        }
    }

    private static double getValue(double[] values, int index) {
        return values != null && index < values.length ? values[index] : Double.NaN;
    }

    private List<OdometryStep> readSteps(double[] fits) {
        final int stepCount = (int) fits[0];
        latestKinematicResidualMeters = fits[1];
        latestYawMismatchRadians = fits[2];
        wasCollisionDetected = fits[3] != 0;
        droppedSampleCount = (int) fits[4];
        gyroJumpCount = (int) fits[5];
        final int fitSize = FIT_HEADER_SIZE + MODULE_READING_SIZE * moduleCount;
        final List<OdometryStep> steps = new ArrayList<>(stepCount);
        for (int i = 0; i < stepCount; i++)
            steps.add(createStep(fits, FITS_HEADER_SIZE + i * fitSize));
        return steps;
    }

    private OdometryStep createStep(double[] fits, int offset) {
        final double startTimeSeconds = fits[offset], endTimeSeconds = fits[offset + 1];
        final double yawChangeRadians = fits[offset + 4];
        final double wheelYawChangeRadians = fits[offset + 5], kinematicResidualMeters = fits[offset + 6], yawMismatchRadians = fits[offset + 7];
        final boolean isCollision = fits[offset + 8] != 0, isGyroJump = fits[offset + 9] != 0;
        final Pose2d endPose = Pose2d.kZero.exp(new Twist2d(fits[offset + 2], fits[offset + 3], yawChangeRadians));
        return new OdometryStep(
                startTimeSeconds,
                endTimeSeconds,
                new Transform3d(Pose3d.kZero, new Pose3d(endPose)),
                calculateStandardDeviations(
                        endTimeSeconds - startTimeSeconds,
                        endPose.getTranslation().getNorm(),
                        Math.abs(yawChangeRadians),
                        kinematicResidualMeters,
                        isGyroJump ? 0 : yawMismatchRadians,
                        isGyroJump,
                        isCollision
                ),
                wheelYawChangeRadians,
                kinematicResidualMeters,
                isCollision,
                isGyroJump,
                fits[offset + 10],
                readModuleReadings(fits, offset + FIT_HEADER_SIZE)
        );
    }

    private PoseStandardDeviations calculateStandardDeviations(double durationSeconds, double stepLengthMeters, double stepRotationRadians,
                                                               double kinematicResidualMeters, double yawMismatchRadians, boolean isGyroJump,
                                                               boolean isCollision) {
        final double translationStandardDeviationMeters = config.calculateTranslationStandardDeviationMeters(durationSeconds, stepLengthMeters,
                kinematicResidualMeters, yawMismatchRadians, isCollision);
        final double rotationStandardDeviationRadians = config.calculateRotationStandardDeviationRadians(durationSeconds, stepRotationRadians,
                isGyroJump, isCollision);
        return new PoseStandardDeviations(
                translationStandardDeviationMeters,
                translationStandardDeviationMeters,
                translationStandardDeviationMeters,
                rotationStandardDeviationRadians,
                rotationStandardDeviationRadians,
                rotationStandardDeviationRadians
        );
    }

    private List<SwerveModuleReading> readModuleReadings(double[] fits, int offset) {
        final List<SwerveModuleReading> moduleReadings = new ArrayList<>(moduleCount);
        for (int module = 0; module < moduleCount; module++) {
            final int moduleOffset = offset + module * MODULE_READING_SIZE;
            moduleReadings.add(new SwerveModuleReading(fits[moduleOffset], fits[moduleOffset + 1], fits[moduleOffset + 2]));
        }
        return Collections.unmodifiableList(moduleReadings);
    }
}
