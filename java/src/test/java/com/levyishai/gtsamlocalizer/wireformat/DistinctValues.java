package com.levyishai.gtsamlocalizer.wireformat;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.OdometryStep;
import com.levyishai.gtsamlocalizer.PoseCandidate;
import com.levyishai.gtsamlocalizer.PoseReset;
import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import com.levyishai.gtsamlocalizer.SwerveModuleReading;
import com.levyishai.gtsamlocalizer.TagFrame;
import com.levyishai.gtsamlocalizer.TagObservation;
import com.levyishai.gtsamlocalizer.config.CameraConfig;
import com.levyishai.gtsamlocalizer.config.EstimationMode;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.config.ReferenceTagHold;
import com.levyishai.gtsamlocalizer.config.TagConfig;
import com.levyishai.gtsamlocalizer.config.TagGauge;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.FrameDecision;
import com.levyishai.gtsamlocalizer.result.FrameReport;
import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.result.InputProblemCounts;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.QuantityEstimate;
import com.levyishai.gtsamlocalizer.result.QuantityKind;
import com.levyishai.gtsamlocalizer.result.ReinitEvent;
import com.levyishai.gtsamlocalizer.result.TagObservationStatistics;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.SortedMap;
import java.util.TreeMap;

/**
 * The Java twin of the native format tests' value generator: the same values in the same order, so the config and batch it builds encode to
 * the native golden files, and the result it builds is the one in the result golden file. Doubles are a count plus a half and rotations are
 * by 0 or 180 degrees about an axis, which both sides represent exactly.
 */
public class DistinctValues {
    private static final Quaternion[] QUATERNIONS = {new Quaternion(1, 0, 0, 0), new Quaternion(0, 1, 0, 0), new Quaternion(0, 0, 1, 0),
            new Quaternion(0, 0, 0, 1)};

    private int count = 0;

    static GTSAMLocalizerConfig createDistinctConfig() {
        final DistinctValues values = new DistinctValues();
        final GTSAMLocalizerConfig config = new GTSAMLocalizerConfig();
        for (int tagID : new int[]{3, 8}) {
            final Pose3d fieldToTag = values.nextPose();
            config.tags.put(tagID, new TagConfig(fieldToTag, values.nextDouble()));
        }
        config.tagEstimation.mode = EstimationMode.ESTIMATED;
        config.tagEstimation.gauge = TagGauge.REFERENCE_TAG;
        config.tagEstimation.referenceTagID = values.nextInt();
        config.tagEstimation.referenceTagHold = ReferenceTagHold.PLANAR_POSE;
        config.tagEstimation.priorPositionStandardDeviationMeters = values.nextDouble();
        config.tagEstimation.priorAngleStandardDeviationRadians = values.nextDouble();
        config.tagEstimation.referenceTagHoldStandardDeviation = values.nextDouble();
        config.odometryScale = values.nextDouble();
        config.odometryScaleMode = EstimationMode.ESTIMATED;
        config.odometryScalePriorStandardDeviation = values.nextDouble();
        for (int cameraID : new int[]{0, 2}) {
            final CameraConfig camera = new CameraConfig();
            final Pose3d robotToCamera = values.nextPose();
            camera.robotToCamera = new Transform3d(robotToCamera.getTranslation(), robotToCamera.getRotation());
            camera.intrinsics = values.nextDoubles(12);
            camera.noiseValues.pixelStandardDeviation = values.nextDouble();
            camera.timeOffsetSeconds = values.nextDouble();
            camera.mountMode = EstimationMode.ESTIMATED;
            camera.intrinsicsMode = cameraID == 0 ? EstimationMode.ESTIMATED : EstimationMode.FIXED;
            camera.timeOffsetMode = cameraID == 0 ? EstimationMode.FIXED : EstimationMode.ESTIMATED;
            camera.mountPriorStandardDeviations = values.nextStandardDeviations();
            camera.intrinsicsPriorStandardDeviations = values.nextDoubles(12);
            camera.timeOffsetPriorStandardDeviationSeconds = values.nextDouble();
            camera.noiseValues.captureTimeStandardDeviationSeconds = values.nextDouble();
            camera.noiseValues.tagShiftStandardDeviationPixels = values.nextDouble();
            config.cameras.put(cameraID, camera);
        }
        config.fieldLengthMeters = values.nextDouble();
        config.fieldWidthMeters = values.nextDouble();
        config.advanced.poseKeyRateHertz = values.nextDouble();
        config.advanced.smootherLagSeconds = values.nextDouble();
        config.advanced.relinearizeSkip = values.nextInt();
        config.advanced.covarianceIntervalSeconds = values.nextDouble();
        config.advanced.estimationReportIntervalSeconds = values.nextDouble();
        config.advanced.estimationUpdateIntervalSeconds = values.nextDouble();
        config.advanced.huberThreshold = values.nextDouble();
        config.advanced.frameGateProbability = values.nextDouble();
        config.advanced.maximumFrameWaitSeconds = values.nextDouble();
        config.advanced.planarHeightStandardDeviationMeters = values.nextDouble();
        config.advanced.planarTiltStandardDeviationRadians = values.nextDouble();
        config.advanced.degradedAfterSeconds = values.nextDouble();
        config.advanced.lostAfterSeconds = values.nextDouble();
        config.advanced.maximumOdometryStepSeconds = values.nextDouble();
        config.advanced.maximumOdometryStepMeters = values.nextDouble();
        config.advanced.maximumOdometryStepRadians = values.nextDouble();
        config.advanced.maximumAbsolutePixel = values.nextDouble();
        config.advanced.maximumAbsoluteFieldCoordinateMeters = values.nextDouble();
        config.advanced.minimumStandardDeviation = values.nextDouble();
        config.advanced.maximumStandardDeviation = values.nextDouble();
        config.advanced.maximumOdometryGapSeconds = values.nextDouble();
        config.maximumSpeedMetersPerSecond = values.nextDouble();
        config.maximumAngularSpeedRadiansPerSecond = values.nextDouble();
        config.advanced.reinit.isEnabled = false;
        config.advanced.reinit.rewindBufferSeconds = values.nextDouble();
        config.advanced.reinit.candidateWindowSeconds = values.nextDouble();
        config.advanced.reinit.agreementDistanceMeters = values.nextDouble();
        config.advanced.reinit.agreementAngleRadians = values.nextDouble();
        config.advanced.reinit.minimumAgreeingCandidates = values.nextInt();
        config.advanced.reinit.maximumSingleTagAmbiguity = values.nextDouble();
        config.advanced.reinit.singleTagHeadingToleranceRadians = values.nextDouble();
        config.advanced.reinit.maximumCandidateTagDistanceMeters = values.nextDouble();
        config.advanced.reinit.maximumCandidateReprojectionErrorPixels = values.nextDouble();
        config.advanced.reinit.headingCorrectionMinimumAngleRadians = values.nextDouble();
        config.advanced.reinit.headingCorrectionMinimumSpanSeconds = values.nextDouble();
        config.advanced.reinit.cooldownSeconds = values.nextDouble();
        config.advanced.reinit.positionStandardDeviationMeters = values.nextDouble();
        config.advanced.reinit.headingStandardDeviationRadians = values.nextDouble();
        config.advanced.reinit.contradictionSeconds = values.nextDouble();
        config.swerveModuleLocations = new Translation2d[2];
        for (int i = 0; i < config.swerveModuleLocations.length; i++) {
            final double xMeters = values.nextDouble();
            config.swerveModuleLocations[i] = new Translation2d(xMeters, values.nextDouble());
        }
        config.advanced.gyroTilt.isEnabled = true;
        config.advanced.gyroTilt.heightStandardDeviationMeters = values.nextDouble();
        config.advanced.gyroTilt.tiltStandardDeviationRadians = values.nextDouble();
        return config;
    }

    static GTSAMCycleBatch createDistinctBatch() {
        final DistinctValues values = new DistinctValues();
        final GTSAMCycleBatch batch = new GTSAMCycleBatch(1234567890123L, values.nextDouble());
        for (int i = 0; i < 2; i++) {
            final double startTimeSeconds = values.nextDouble(), endTimeSeconds = values.nextDouble();
            final Pose3d motion = values.nextPose();
            final PoseStandardDeviations standardDeviations = values.nextStandardDeviations();
            final double wheelYawChangeRadians = values.nextDouble(), kinematicResidualMeters = values.nextDouble();
            final double gyroYawChangeRadians = values.nextDouble();
            final List<SwerveModuleReading> moduleReadings = new ArrayList<>();
            for (int module = 0; module < (i == 0 ? 2 : 0); module++) {
                final double driveDistanceChangeMeters = values.nextDouble(), startSteeringAngleRadians = values.nextDouble();
                moduleReadings.add(new SwerveModuleReading(driveDistanceChangeMeters, startSteeringAngleRadians, values.nextDouble()));
            }
            final double gyroRollRadians = values.nextDouble(), gyroPitchRadians = values.nextDouble();
            batch.addOdometry(new OdometryStep(startTimeSeconds, endTimeSeconds, new Transform3d(motion.getTranslation(), motion.getRotation()),
                    standardDeviations, wheelYawChangeRadians, kinematicResidualMeters, i == 0, i == 1, gyroYawChangeRadians, moduleReadings,
                    gyroRollRadians, gyroPitchRadians));
        }
        final double resetTimeSeconds = values.nextDouble();
        final Pose3d resetPose = values.nextPose();
        batch.addReset(new PoseReset(resetTimeSeconds, resetPose, values.nextStandardDeviations()));
        for (int i = 0; i < 2; i++) {
            final int cameraID = values.nextInt();
            final double captureTimeSeconds = values.nextDouble();
            final List<TagObservation> tags = new ArrayList<>();
            for (int j = 0; j < 2; j++) {
                final int tagID = values.nextInt();
                tags.add(new TagObservation(tagID, values.nextDoubles(8)));
            }
            Transform3d robotToCamera = null;
            if (i == 1) {
                final Pose3d pose = values.nextPose();
                robotToCamera = new Transform3d(pose.getTranslation(), pose.getRotation());
            }
            batch.addTagFrame(new TagFrame(cameraID, captureTimeSeconds, tags, robotToCamera));
        }
        batch.addPoseCandidate(values.nextCandidate());
        batch.addPoseCandidate(values.nextCandidate());
        batch.requestReinit();
        return batch;
    }

    public static GTSAMLocalizerResult createDistinctResult() {
        final DistinctValues values = new DistinctValues();
        final double poseTimeSeconds = values.nextDouble();
        final Pose3d fieldToRobot = values.nextPose();
        final List<Double> covariance = values.nextDoubleList(36);
        final double covarianceAgeSeconds = values.nextDouble(), fieldXStandardDeviationMeters = values.nextDouble(),
                fieldYStandardDeviationMeters = values.nextDouble(), headingStandardDeviationRadians = values.nextDouble();
        final double secondsSinceLastAcceptedFrame = values.nextDouble();
        final List<FrameReport> frameReports = new ArrayList<>();
        for (FrameDecision decision : new FrameDecision[]{FrameDecision.REJECTED_OUT_OF_VIEW, FrameDecision.ACCEPTED}) {
            final int cameraID = values.nextInt();
            final double captureTimeSeconds = values.nextDouble();
            final double chiSquare = values.nextDouble(), chiSquareThreshold = values.nextDouble(), rmsPixelError = values.nextDouble();
            frameReports.add(new FrameReport(cameraID, captureTimeSeconds, decision, chiSquare, chiSquareThreshold, rmsPixelError,
                    List.of(values.nextInt(), values.nextInt())));
        }
        final double eventTimeSeconds = values.nextDouble();
        final Pose3d previousPose = values.nextPose(), newPose = values.nextPose();
        final double distanceMeters = values.nextDouble(), distanceStandardDeviations = values.nextDouble();
        final int agreeingCandidates = values.nextInt(), agreeingCameras = values.nextInt();
        final List<PoseCandidate> candidates = List.of(values.nextCandidate(), values.nextCandidate());
        final int acceptedFrames = values.nextInt(), rejectedFrames = values.nextInt();
        final ReinitEvent event = new ReinitEvent(eventTimeSeconds, true, false, previousPose, newPose, distanceMeters, distanceStandardDeviations,
                agreeingCandidates, agreeingCameras, candidates, true, acceptedFrames, rejectedFrames);
        final int reinitCount = values.nextInt();
        final double reportTimeSeconds = values.nextDouble();
        final List<QuantityEstimate> quantities = new ArrayList<>();
        for (QuantityKind kind : new QuantityKind[]{QuantityKind.CAMERA_INTRINSICS, QuantityKind.ODOMETRY_SCALE}) {
            final int id = values.nextInt();
            final List<Double> value = values.nextDoubleList(3), startValue = values.nextDoubleList(2),
                    standardDeviations = values.nextDoubleList(4), priorStandardDeviations = values.nextDoubleList(1);
            quantities.add(new QuantityEstimate(kind, id, value, startValue, standardDeviations, priorStandardDeviations,
                    kind == QuantityKind.ODOMETRY_SCALE));
        }
        final SortedMap<Integer, TagObservationStatistics> tagStatistics = new TreeMap<>();
        for (int tagID : new int[]{4, 9}) {
            final int frameCount = values.nextInt();
            tagStatistics.put(tagID, new TagObservationStatistics(frameCount, values.nextDouble(), values.nextDouble(), values.nextDouble(),
                    values.nextDouble(), values.nextDouble()));
        }
        final InputProblemCounts inputProblemCounts = new InputProblemCounts(values.nextInt(), values.nextInt(), values.nextInt(), values.nextInt(),
                values.nextInt(), values.nextInt(), values.nextInt());
        return new GTSAMLocalizerResult(-987654321098L, true, poseTimeSeconds, fieldToRobot, false, covariance, covarianceAgeSeconds,
                fieldXStandardDeviationMeters, fieldYStandardDeviationMeters, headingStandardDeviationRadians, Health.DEGRADED,
                secondsSinceLastAcceptedFrame, true, "A fault, with UTF-8: é", frameReports, List.of(event), reinitCount,
                Optional.of(new EstimationReport(reportTimeSeconds, quantities, tagStatistics)), inputProblemCounts, 5000000001L, 7);
    }

    private double nextDouble() {
        return ++count + 0.5;
    }

    private int nextInt() {
        return ++count;
    }

    private Pose3d nextPose() {
        final Rotation3d rotation = new Rotation3d(QUATERNIONS[++count % 4]);
        final double x = nextDouble(), y = nextDouble(), z = nextDouble();
        return new Pose3d(new Translation3d(x, y, z), rotation);
    }

    private PoseStandardDeviations nextStandardDeviations() {
        return new PoseStandardDeviations(nextDouble(), nextDouble(), nextDouble(), nextDouble(), nextDouble(), nextDouble());
    }

    private double[] nextDoubles(int size) {
        final double[] values = new double[size];
        for (int i = 0; i < size; i++)
            values[i] = nextDouble();
        return values;
    }

    private List<Double> nextDoubleList(int size) {
        final List<Double> values = new ArrayList<>();
        for (double value : nextDoubles(size))
            values.add(value);
        return values;
    }

    private PoseCandidate nextCandidate() {
        final int cameraID = nextInt();
        final double timeSeconds = nextDouble();
        final Pose3d fieldToRobot = nextPose();
        final double ambiguity = nextDouble();
        return new PoseCandidate(cameraID, timeSeconds, fieldToRobot, ambiguity, nextInt());
    }
}
