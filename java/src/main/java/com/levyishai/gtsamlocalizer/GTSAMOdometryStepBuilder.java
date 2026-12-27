package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import com.levyishai.gtsamlocalizer.config.SwerveCalibrationParameters;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * An optional helper that turns consecutive swerve odometry samples (module positions, optional raw module velocities, and gyro yaw)
 * into odometry steps. Robot code may build its {@link OdometryStep}s any other way.
 * <p>
 * Compared to plain unweighted endpoint-angle kinematics, this builder:
 * <ul>
 *     <li>projects each module's displacement onto the shortest-arc midpoint steering angle across the step, avoiding lateral heading
 *     bias and phantom residuals during rapid steering slews;</li>
 *     <li>applies optional per-module wheel radius scales, steering zero offsets, and gyro scale ({@link SwerveCalibrationParameters});</li>
 *     <li>solves the step's chassis translation with gyro-constrained, median-initialized robust IRLS across modules, so a single
 *     slipping or airborne wheel is rejected from the translation estimate instead of biasing it;</li>
 *     <li>optionally cross-checks raw wheel speeds and gyro angular rate ({@link SwerveModuleState}) against integrated displacements and
 *     exposes low-latency instantaneous {@link ChassisSpeeds};</li>
 *     <li>grows each step's uncertainty with the noise formula in {@link OdometryStepConfig} (and optionally splits kinematic residual
 *     uncertainty anisotropically between the robot's x and y axes).</li>
 * </ul>
 * Every step still carries the unweighted kinematic residual and wheel-only yaw change, so the offline tools can fit the noise formula's
 * values and calibrate the wheel scale.
 * <p>
 * The step's rotation comes from the gyro, like WPILib's swerve odometry, except on a gyro jump: when the gyro is set (as a pose reset
 * usually does), the step across the jump takes its rotation from the wheels instead, with a larger uncertainty, so the jump never reaches
 * the localizer as motion. A jump is recognized by a large wheel versus gyro mismatch, or a smaller one shortly after
 * {@link #expectGyroJump}.
 * <p>
 * It is not thread-safe: call it from one thread (the odometry thread, say), or synchronize the calls.
 */
public class GTSAMOdometryStepBuilder {
    private static final int IRLS_ITERATIONS = 6;
    private static final double ANISOTROPIC_CROSS_AXIS_FLOOR = 0.25;
    private static final double SLIP_DETECTION_WEIGHT_THRESHOLD = 0.5;
    private static final double MINIMUM_NORMAL_EQUATION_DETERMINANT = 1e-12;

    private final OdometryStepConfig config;
    private final SwerveCalibrationParameters calibration;
    private final Translation2d[] moduleLocations;
    private final double[] moduleX;
    private final double[] moduleY;
    // Scratch buffers reused per step to avoid allocations on the 250 Hz odometry loop.
    private final double[] measX;
    private final double[] measY;
    private final double[] impliedTx;
    private final double[] impliedTy;
    private final double[] weights;
    private final double[] priorWeights;
    private final double[] sortBuffer;

    private SwerveModulePosition[] previousWheelPositions = null;
    private SwerveModuleState[] previousModuleStates = null;
    private Rotation2d previousGyroRotation = null;
    private double previousTimestampSeconds = 0;
    private double collisionEndTimestampSeconds = Double.NEGATIVE_INFINITY;
    private double expectedGyroJumpEndTimestampSeconds = Double.NEGATIVE_INFINITY;
    private double latestKinematicResidualMeters = 0, latestYawMismatchRadians = 0;
    private int latestSlippingModuleCount = 0;
    private ChassisSpeeds latestChassisSpeeds = new ChassisSpeeds();
    private boolean wasCollisionDetected = false;
    private int droppedSampleCount = 0, gyroJumpCount = 0;

    /**
     * @param moduleLocations the swerve modules' locations relative to the robot's center, in the order of the wheel positions
     * @param config          the noise formula and the thresholds, read on every step, so a change to it takes effect on the next step
     * @throws IllegalArgumentException if a value of the config cannot be used (see {@link OdometryStepConfig#validate}) or fewer than
     *                                  two module locations are given
     */
    public GTSAMOdometryStepBuilder(Translation2d[] moduleLocations, OdometryStepConfig config) {
        this(moduleLocations, config, SwerveCalibrationParameters.identity(moduleLocations == null ? 0 : moduleLocations.length));
    }

    /**
     * @param moduleLocations the swerve modules' locations relative to the robot's center, in the order of the wheel positions
     * @param config          the noise formula and the thresholds, read on every step, so a change to it takes effect on the next step
     * @param calibration     per-module wheel radius scales, steering zero offsets, and gyro scale
     * @throws IllegalArgumentException if module locations, config, or calibration cannot be used
     */
    public GTSAMOdometryStepBuilder(Translation2d[] moduleLocations, OdometryStepConfig config, SwerveCalibrationParameters calibration) {
        if (moduleLocations == null || moduleLocations.length < 2)
            throw new IllegalArgumentException("GTSAMOdometryStepBuilder requires at least 2 module locations");
        if (config == null)
            throw new IllegalArgumentException("OdometryStepConfig must not be null");
        if (calibration == null)
            throw new IllegalArgumentException("SwerveCalibrationParameters must not be null");
        config.validate();
        calibration.validate(moduleLocations.length);
        this.moduleLocations = moduleLocations.clone();
        this.moduleX = new double[moduleLocations.length];
        this.moduleY = new double[moduleLocations.length];
        for (int i = 0; i < moduleLocations.length; i++) {
            if (moduleLocations[i] == null || !Double.isFinite(moduleLocations[i].getX()) || !Double.isFinite(moduleLocations[i].getY()))
                throw new IllegalArgumentException("moduleLocations[" + i + "] must be finite");
            this.moduleX[i] = moduleLocations[i].getX();
            this.moduleY[i] = moduleLocations[i].getY();
        }
        this.measX = new double[moduleLocations.length];
        this.measY = new double[moduleLocations.length];
        this.impliedTx = new double[moduleLocations.length];
        this.impliedTy = new double[moduleLocations.length];
        this.weights = new double[moduleLocations.length];
        this.priorWeights = new double[moduleLocations.length];
        this.sortBuffer = new double[moduleLocations.length];
        this.config = config;
        this.calibration = calibration;
    }

    /**
     * Builds the steps between consecutive samples, including the step from the previous call's last sample. All arrays hold one value
     * per sample, in time order. A sample whose time does not move forward, or is not a finite number, is skipped, so the next step spans
     * it. The samples are copied, so the caller may reuse its arrays and positions.
     *
     * @param wheelPositions           the module positions of each sample
     * @param gyroRotations            the gyro's yaw at each sample
     * @param timestampsSeconds        the time of each sample, on the robot clock
     * @param pitchDegrees             the gyro's pitch at each sample, or an empty array when unknown
     * @param rollDegrees              the gyro's roll at each sample, or an empty array when unknown
     * @param horizontalAccelerationsG the gyro's horizontal acceleration magnitude at each sample, in g, or an empty array when unknown
     * @return the steps, in time order
     */
    public List<OdometryStep> addSamples(SwerveModulePosition[][] wheelPositions, Rotation2d[] gyroRotations, double[] timestampsSeconds,
                                         double[] pitchDegrees, double[] rollDegrees, double[] horizontalAccelerationsG) {
        return addSamples(wheelPositions, null, gyroRotations, null, timestampsSeconds, pitchDegrees, rollDegrees,
                horizontalAccelerationsG);
    }

    /**
     * Builds the steps between consecutive samples while optionally incorporating raw instantaneous module velocities and gyro angular
     * rate. When {@code moduleStates} is supplied, each module's average speed over the step is cross-checked against its integrated
     * drive-encoder displacement (downweighting stale or slipping modules) and {@link #getLatestChassisSpeeds()} is updated directly from
     * the robust wheel velocities and gyro rate.
     *
     * @param wheelPositions           the module positions of each sample
     * @param moduleStates             optional raw module states (speed and angle) of each sample, or null/empty when unavailable
     * @param gyroRotations            the gyro's yaw at each sample
     * @param gyroYawRatesRadPerSec    optional gyro angular rate at each sample in rad/s, or null/empty when unavailable
     * @param timestampsSeconds        the time of each sample, on the robot clock
     * @param pitchDegrees             the gyro's pitch at each sample, or null/empty when unknown
     * @param rollDegrees              the gyro's roll at each sample, or null/empty when unknown
     * @param horizontalAccelerationsG the gyro's horizontal acceleration magnitude at each sample, in g, or null/empty when unknown
     * @return the steps, in time order
     */
    public List<OdometryStep> addSamples(SwerveModulePosition[][] wheelPositions, SwerveModuleState[][] moduleStates,
                                         Rotation2d[] gyroRotations, double[] gyroYawRatesRadPerSec, double[] timestampsSeconds,
                                         double[] pitchDegrees, double[] rollDegrees, double[] horizontalAccelerationsG) {
        final List<OdometryStep> steps = new ArrayList<>();
        if (wheelPositions == null || gyroRotations == null || timestampsSeconds == null)
            return steps;
        final int sampleCount = Math.min(wheelPositions.length, Math.min(gyroRotations.length, timestampsSeconds.length));
        wasCollisionDetected = false;
        for (int i = 0; i < sampleCount; i++) {
            // A sample without a finite time, valid module positions, or valid gyro rotation must be skipped so it never poisons state.
            if (!Double.isFinite(timestampsSeconds[i]) || !isValidSample(wheelPositions[i], gyroRotations[i])) {
                droppedSampleCount++;
                continue;
            }
            if (isCollision(i, pitchDegrees, rollDegrees, horizontalAccelerationsG))
                collisionEndTimestampSeconds = timestampsSeconds[i] + config.collisionHoldSeconds;
            final SwerveModuleState[] currentStates = getValidStates(moduleStates, i);
            final double gyroYawRate = getFiniteOrNaN(gyroYawRatesRadPerSec, i);
            if (previousWheelPositions != null) {
                if (!(timestampsSeconds[i] > previousTimestampSeconds)) {
                    droppedSampleCount++;
                    continue;
                }
                steps.add(createStep(wheelPositions[i], currentStates, gyroRotations[i], gyroYawRate, timestampsSeconds[i]));
            } else if (currentStates != null) {
                latestChassisSpeeds = estimateInstantaneousChassisSpeeds(currentStates, gyroYawRate);
            }
            previousWheelPositions = copyPositions(wheelPositions[i]);
            previousModuleStates = currentStates != null ? copyStates(currentStates) : null;
            previousGyroRotation = gyroRotations[i];
            previousTimestampSeconds = timestampsSeconds[i];
        }
        return steps;
    }

    /**
     * Notes that the gyro is about to be set, as a pose reset usually does, so the first step with a wheel versus gyro mismatch past the
     * smaller threshold in the following moments is taken as the jump.
     *
     * @param timestampSeconds the time the gyro is set, on the robot clock
     */
    public void expectGyroJump(double timestampSeconds) {
        expectedGyroJumpEndTimestampSeconds = timestampSeconds + config.expectedGyroJumpWindowSeconds;
    }

    /**
     * @return the kinematic residual of the newest step, in meters
     */
    public double getLatestKinematicResidualMeters() {
        return latestKinematicResidualMeters;
    }

    /**
     * @return the wheel versus gyro yaw mismatch of the newest step, in radians
     */
    public double getLatestYawMismatchRadians() {
        return latestYawMismatchRadians;
    }

    /**
     * @return how many modules were strongly downweighted as slipping/outlier during the newest step
     */
    public int getLatestSlippingModuleCount() {
        return latestSlippingModuleCount;
    }

    /**
     * @return the newest step's estimated robot-frame chassis velocity (from raw wheel speeds + gyro rate when provided, otherwise from
     * the robust step twist divided by step duration)
     */
    public ChassisSpeeds getLatestChassisSpeeds() {
        return latestChassisSpeeds;
    }

    /**
     * @return whether a collision was detected, or was still being held, during the last call's samples
     */
    public boolean wasCollisionDetected() {
        return wasCollisionDetected;
    }

    /**
     * @return how many samples were skipped since this builder was created, because their time did not move forward or their values were
     * not finite
     */
    public int getDroppedSampleCount() {
        return droppedSampleCount;
    }

    /**
     * @return how many steps were taken as gyro jumps since this builder was created
     */
    public int getGyroJumpCount() {
        return gyroJumpCount;
    }

    private OdometryStep createStep(SwerveModulePosition[] wheelPositions, SwerveModuleState[] moduleStates, Rotation2d gyroRotation,
                                    double gyroYawRateRadPerSec, double timestampSeconds) {
        final double durationSeconds = timestampSeconds - previousTimestampSeconds;
        final int n = moduleLocations.length;

        // 1. Midpoint (trapezoidal) steer-angle projection with optional per-module wheel scale and steer zero offset.
        for (int i = 0; i < n; i++) {
            final double rawDeltaMeters = wheelPositions[i].distanceMeters - previousWheelPositions[i].distanceMeters;
            final double deltaMeters = calibration.wheelRadiusScale(i) * rawDeltaMeters;
            final double prevAngle = previousWheelPositions[i].angle.getRadians();
            final double currAngle = wheelPositions[i].angle.getRadians();
            final double midpointAngle = prevAngle + 0.5 * MathUtil.angleModulus(currAngle - prevAngle) +
                    calibration.steerZeroOffsetRadians(i);
            measX[i] = deltaMeters * Math.cos(midpointAngle);
            measY[i] = deltaMeters * Math.sin(midpointAngle);

            // Optional velocity-consistency prior weight when raw wheel speeds are provided for both endpoints.
            priorWeights[i] = 1.0;
            if (moduleStates != null && previousModuleStates != null && config.wheelVelocityMismatchScaleMetersPerSecond > 0) {
                final double avgSpeed = 0.5 * (previousModuleStates[i].speedMetersPerSecond + moduleStates[i].speedMetersPerSecond) *
                        calibration.wheelRadiusScale(i);
                final double positionSpeed = deltaMeters / durationSeconds;
                final double ratio = Math.abs(avgSpeed - positionSpeed) / config.wheelVelocityMismatchScaleMetersPerSecond;
                priorWeights[i] = 1.0 / (1.0 + ratio * ratio);
            }
        }

        // 2. Unweighted 3-DOF midpoint least-squares fit for wheel-only yaw and the standard kinematic residual signal.
        final Twist2d olsWheelTwist = solveWeighted3DofTwist(null);
        final double rawGyroYawChangeRadians = MathUtil.angleModulus(gyroRotation.minus(previousGyroRotation).getRadians());
        final double gyroYawChangeRadians = calibration.gyroScale() * rawGyroYawChangeRadians;
        final double yawMismatchRadians = Math.abs(MathUtil.angleModulus(olsWheelTwist.dtheta - gyroYawChangeRadians));

        double residualXSq = 0;
        double residualYSq = 0;
        for (int i = 0; i < n; i++) {
            final double predX = olsWheelTwist.dx - olsWheelTwist.dtheta * moduleY[i];
            final double predY = olsWheelTwist.dy + olsWheelTwist.dtheta * moduleX[i];
            final double ex = measX[i] - predX;
            final double ey = measY[i] - predY;
            residualXSq += ex * ex;
            residualYSq += ey * ey;
        }
        final double residualXMeters = Math.sqrt(residualXSq);
        final double residualYMeters = Math.sqrt(residualYSq);
        latestKinematicResidualMeters = Math.sqrt(residualXSq + residualYSq);
        latestYawMismatchRadians = yawMismatchRadians;

        final boolean isGyroJump = isGyroJump(yawMismatchRadians, timestampSeconds);
        if (isGyroJump) {
            gyroJumpCount++;
            expectedGyroJumpEndTimestampSeconds = Double.NEGATIVE_INFINITY;
        }

        // 3. Robust chassis twist solve:
        //    - Normal step: trust calibrated gyro dtheta and solve (dx, dy) via median-initialized Cauchy IRLS.
        //    - Gyro jump step: solve 3-DOF (dx, dy, dtheta) via robust IRLS so wheel yaw is used safely.
        final double dx;
        final double dy;
        final double yawChangeRadians;
        if (!isGyroJump) {
            yawChangeRadians = gyroYawChangeRadians;
            final double[] robustTranslation = solveGyroConstrainedRobustTranslation(yawChangeRadians);
            dx = robustTranslation[0];
            dy = robustTranslation[1];
        } else {
            final Twist2d robustWheelTwist = solveRobust3DofTwist(olsWheelTwist);
            dx = robustWheelTwist.dx;
            dy = robustWheelTwist.dy;
            yawChangeRadians = robustWheelTwist.dtheta;
        }

        if (moduleStates != null) {
            latestChassisSpeeds = estimateInstantaneousChassisSpeeds(moduleStates, gyroYawRateRadPerSec);
        } else {
            latestChassisSpeeds = new ChassisSpeeds(dx / durationSeconds, dy / durationSeconds, yawChangeRadians / durationSeconds);
        }

        final Pose2d endPose = Pose2d.kZero.exp(new Twist2d(dx, dy, yawChangeRadians));
        final boolean isCollision = timestampSeconds <= collisionEndTimestampSeconds;
        wasCollisionDetected |= isCollision;
        return new OdometryStep(
                previousTimestampSeconds,
                timestampSeconds,
                new Transform3d(Pose3d.kZero, new Pose3d(endPose)),
                calculateStandardDeviations(
                        durationSeconds,
                        endPose.getTranslation().getNorm(),
                        Math.abs(yawChangeRadians),
                        latestKinematicResidualMeters,
                        residualXMeters,
                        residualYMeters,
                        isGyroJump ? 0 : yawMismatchRadians,
                        isGyroJump,
                        isCollision
                ),
                olsWheelTwist.dtheta,
                latestKinematicResidualMeters,
                isCollision,
                isGyroJump
        );
    }

    /**
     * Given the trusted gyro yaw change, each module provides an independent direct measurement of chassis translation:
     * {@code tx_i = measX_i + dtheta * y_i}, {@code ty_i = measY_i - dtheta * x_i}.
     * Initializes at the component-wise median (immune to a single arbitrary slipping wheel on 4-module swerve) and refines with
     * deterministic Cauchy IRLS.
     */
    private double[] solveGyroConstrainedRobustTranslation(double gyroYawChangeRadians) {
        final int n = moduleLocations.length;
        for (int i = 0; i < n; i++) {
            impliedTx[i] = measX[i] + gyroYawChangeRadians * moduleY[i];
            impliedTy[i] = measY[i] - gyroYawChangeRadians * moduleX[i];
        }

        final double scale = config.moduleSlipRobustScaleMeters;
        if (!(scale > 0) || n < 3) {
            double wxSum = 0, wySum = 0, wSum = 0;
            int slipping = 0;
            for (int i = 0; i < n; i++) {
                final double w = priorWeights[i];
                wxSum += w * impliedTx[i];
                wySum += w * impliedTy[i];
                wSum += w;
                if (w < SLIP_DETECTION_WEIGHT_THRESHOLD)
                    slipping++;
            }
            latestSlippingModuleCount = slipping;
            return new double[]{wxSum / wSum, wySum / wSum};
        }

        // Median initialization rejects up to floor((n - 1) / 2) arbitrarily corrupted modules before the first IRLS iteration.
        double dx = median(impliedTx, n);
        double dy = median(impliedTy, n);
        final double invScaleSq = 1.0 / (scale * scale);

        for (int iter = 0; iter < IRLS_ITERATIONS; iter++) {
            double wxSum = 0, wySum = 0, wSum = 0;
            for (int i = 0; i < n; i++) {
                final double ex = impliedTx[i] - dx;
                final double ey = impliedTy[i] - dy;
                final double rSq = ex * ex + ey * ey;
                final double w = priorWeights[i] / (1.0 + rSq * invScaleSq);
                weights[i] = w;
                wxSum += w * impliedTx[i];
                wySum += w * impliedTy[i];
                wSum += w;
            }
            if (!(wSum > 0))
                break;
            dx = wxSum / wSum;
            dy = wySum / wSum;
        }

        int slipping = 0;
        for (int i = 0; i < n; i++) {
            if (weights[i] < SLIP_DETECTION_WEIGHT_THRESHOLD)
                slipping++;
        }
        latestSlippingModuleCount = slipping;
        return new double[]{dx, dy};
    }

    /**
     * Solves weighted 3-DOF planar twist (dx, dy, dtheta) minimizing sum_i w_i * ||m_i - (dx - dtheta * y_i, dy + dtheta * x_i)||^2
     * via the exact 3x3 symmetric normal equations.
     */
    private Twist2d solveWeighted3DofTwist(double[] moduleWeights) {
        final int n = moduleLocations.length;
        double sumW = 0, sumWX = 0, sumWY = 0, sumWR2 = 0;
        double b0 = 0, b1 = 0, b2 = 0;
        for (int i = 0; i < n; i++) {
            final double w = moduleWeights == null ? 1.0 : moduleWeights[i];
            final double x = moduleX[i];
            final double y = moduleY[i];
            final double mx = measX[i];
            final double my = measY[i];
            sumW += w;
            sumWX += w * x;
            sumWY += w * y;
            sumWR2 += w * (x * x + y * y);
            b0 += w * mx;
            b1 += w * my;
            b2 += w * (-y * mx + x * my);
        }

        // Normal matrix A is:
        // [  sumW   0      -sumWY ] [ dx     ]   [ b0 ]
        // [  0      sumW    sumWX ] [ dy     ] = [ b1 ]
        // [ -sumWY  sumWX   sumWR2] [ dtheta ]   [ b2 ]
        if (!(sumW > MINIMUM_NORMAL_EQUATION_DETERMINANT))
            return new Twist2d();
        final double invSumW = 1.0 / sumW;
        final double schur = sumWR2 - invSumW * (sumWX * sumWX + sumWY * sumWY);
        if (!(schur > MINIMUM_NORMAL_EQUATION_DETERMINANT))
            return new Twist2d(b0 * invSumW, b1 * invSumW, 0);
        final double dtheta = (b2 + invSumW * (sumWY * b0 - sumWX * b1)) / schur;
        final double dx = (b0 + sumWY * dtheta) * invSumW;
        final double dy = (b1 - sumWX * dtheta) * invSumW;
        return new Twist2d(dx, dy, dtheta);
    }

    private Twist2d solveRobust3DofTwist(Twist2d initialTwist) {
        final int n = moduleLocations.length;
        final double scale = config.moduleSlipRobustScaleMeters;
        if (!(scale > 0) || n < 4) {
            latestSlippingModuleCount = 0;
            return initialTwist;
        }
        Twist2d twist = initialTwist;
        final double invScaleSq = 1.0 / (scale * scale);
        for (int iter = 0; iter < IRLS_ITERATIONS; iter++) {
            for (int i = 0; i < n; i++) {
                final double ex = measX[i] - (twist.dx - twist.dtheta * moduleY[i]);
                final double ey = measY[i] - (twist.dy + twist.dtheta * moduleX[i]);
                final double rSq = ex * ex + ey * ey;
                weights[i] = priorWeights[i] / (1.0 + rSq * invScaleSq);
            }
            twist = solveWeighted3DofTwist(weights);
        }
        int slipping = 0;
        for (int i = 0; i < n; i++) {
            if (weights[i] < SLIP_DETECTION_WEIGHT_THRESHOLD)
                slipping++;
        }
        latestSlippingModuleCount = slipping;
        return twist;
    }

    /**
     * Computes instantaneous robot-frame chassis velocity directly from raw module states and optional gyro angular rate.
     */
    private ChassisSpeeds estimateInstantaneousChassisSpeeds(SwerveModuleState[] states, double gyroYawRateRadPerSec) {
        final int n = moduleLocations.length;
        double sumX = 0, sumY = 0, sumR2 = 0, b0 = 0, b1 = 0, b2 = 0;
        for (int i = 0; i < n; i++) {
            final double speed = calibration.wheelRadiusScale(i) * states[i].speedMetersPerSecond;
            final double angle = states[i].angle.getRadians() + calibration.steerZeroOffsetRadians(i);
            final double vx = speed * Math.cos(angle);
            final double vy = speed * Math.sin(angle);
            final double x = moduleX[i];
            final double y = moduleY[i];
            sumX += x;
            sumY += y;
            sumR2 += x * x + y * y;
            b0 += vx;
            b1 += vy;
            b2 += -y * vx + x * vy;
        }
        final double invN = 1.0 / n;
        final double omega;
        if (Double.isFinite(gyroYawRateRadPerSec)) {
            omega = calibration.gyroScale() * gyroYawRateRadPerSec;
        } else {
            final double schur = sumR2 - invN * (sumX * sumX + sumY * sumY);
            omega = schur > MINIMUM_NORMAL_EQUATION_DETERMINANT ? (b2 + invN * (sumY * b0 - sumX * b1)) / schur : 0;
        }
        final double vx = (b0 + sumY * omega) * invN;
        final double vy = (b1 - sumX * omega) * invN;
        return new ChassisSpeeds(vx, vy, omega);
    }

    private double median(double[] values, int count) {
        System.arraycopy(values, 0, sortBuffer, 0, count);
        Arrays.sort(sortBuffer, 0, count);
        final int mid = count / 2;
        return (count % 2 == 1) ? sortBuffer[mid] : 0.5 * (sortBuffer[mid - 1] + sortBuffer[mid]);
    }

    private boolean isGyroJump(double yawMismatchRadians, double timestampSeconds) {
        if (yawMismatchRadians > config.unexpectedGyroJumpThresholdRadians)
            return true;
        return timestampSeconds <= expectedGyroJumpEndTimestampSeconds && yawMismatchRadians > config.expectedGyroJumpThresholdRadians;
    }

    private PoseStandardDeviations calculateStandardDeviations(double durationSeconds, double stepLengthMeters, double stepRotationRadians,
                                                               double kinematicResidualMeters, double residualXMeters, double residualYMeters,
                                                               double yawMismatchRadians, boolean isGyroJump, boolean isCollision) {
        final double totalTranslationStdDev = config.calculateTranslationStandardDeviationMeters(durationSeconds, stepLengthMeters,
                kinematicResidualMeters, yawMismatchRadians, isCollision);
        final double translationXStdDev;
        final double translationYStdDev;
        if (config.enableAnisotropicResidualUncertainty && kinematicResidualMeters > 0) {
            final double floorResidual = ANISOTROPIC_CROSS_AXIS_FLOOR * kinematicResidualMeters;
            translationXStdDev = config.calculateTranslationStandardDeviationMeters(durationSeconds, stepLengthMeters,
                    Math.max(residualXMeters, floorResidual), yawMismatchRadians, isCollision);
            translationYStdDev = config.calculateTranslationStandardDeviationMeters(durationSeconds, stepLengthMeters,
                    Math.max(residualYMeters, floorResidual), yawMismatchRadians, isCollision);
        } else {
            translationXStdDev = totalTranslationStdDev;
            translationYStdDev = totalTranslationStdDev;
        }
        final double rotationStandardDeviationRadians = config.calculateRotationStandardDeviationRadians(durationSeconds, stepRotationRadians,
                isGyroJump, isCollision);
        return new PoseStandardDeviations(
                translationXStdDev,
                translationYStdDev,
                totalTranslationStdDev,
                rotationStandardDeviationRadians,
                rotationStandardDeviationRadians,
                rotationStandardDeviationRadians
        );
    }

    private boolean isValidSample(SwerveModulePosition[] positions, Rotation2d gyroRotation) {
        if (positions == null || positions.length != moduleLocations.length || gyroRotation == null)
            return false;
        if (!Double.isFinite(gyroRotation.getRadians()))
            return false;
        for (int i = 0; i < positions.length; i++) {
            final SwerveModulePosition p = positions[i];
            if (p == null || p.angle == null || !Double.isFinite(p.distanceMeters) || !Double.isFinite(p.angle.getRadians()))
                return false;
        }
        return true;
    }

    private SwerveModuleState[] getValidStates(SwerveModuleState[][] allStates, int index) {
        if (allStates == null || index >= allStates.length)
            return null;
        final SwerveModuleState[] states = allStates[index];
        if (states == null || states.length != moduleLocations.length)
            return null;
        for (int i = 0; i < states.length; i++) {
            final SwerveModuleState s = states[i];
            if (s == null || s.angle == null || !Double.isFinite(s.speedMetersPerSecond) || !Double.isFinite(s.angle.getRadians()))
                return null;
        }
        return states;
    }

    private static double getFiniteOrNaN(double[] values, int index) {
        if (values == null || index >= values.length || !Double.isFinite(values[index]))
            return Double.NaN;
        return values[index];
    }

    private boolean isCollision(int sampleIndex, double[] pitchDegrees, double[] rollDegrees, double[] horizontalAccelerationsG) {
        return isAbove(pitchDegrees, sampleIndex, config.collisionTiltThresholdDegrees) ||
                isAbove(rollDegrees, sampleIndex, config.collisionTiltThresholdDegrees) ||
                isAbove(horizontalAccelerationsG, sampleIndex, config.collisionHorizontalAccelerationThresholdG);
    }

    private boolean isAbove(double[] values, int index, double threshold) {
        return values != null && index < values.length && Double.isFinite(values[index]) && Math.abs(values[index]) > threshold;
    }

    private static SwerveModulePosition[] copyPositions(SwerveModulePosition[] wheelPositions) {
        final SwerveModulePosition[] copied = new SwerveModulePosition[wheelPositions.length];
        for (int i = 0; i < wheelPositions.length; i++)
            copied[i] = wheelPositions[i].copy();
        return copied;
    }

    private static SwerveModuleState[] copyStates(SwerveModuleState[] moduleStates) {
        final SwerveModuleState[] copied = new SwerveModuleState[moduleStates.length];
        for (int i = 0; i < moduleStates.length; i++)
            copied[i] = new SwerveModuleState(moduleStates[i].speedMetersPerSecond, moduleStates[i].angle);
        return copied;
    }
}
