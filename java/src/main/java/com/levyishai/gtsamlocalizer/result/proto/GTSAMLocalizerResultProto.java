package com.levyishai.gtsamlocalizer.result.proto;

import com.levyishai.gtsamlocalizer.PoseCandidate;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufFrameDecision;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufFrameReport;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufGTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufHealth;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufInputProblemCounts;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufPoseCandidate;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufReinitEvent;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufTurnedCamera;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.FrameDecision;
import com.levyishai.gtsamlocalizer.result.FrameReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.result.InputProblemCounts;
import com.levyishai.gtsamlocalizer.result.ReinitEvent;
import com.levyishai.gtsamlocalizer.result.TurnedCamera;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.util.protobuf.Protobuf;
import us.hebi.quickbuf.Descriptors.Descriptor;
import us.hebi.quickbuf.RepeatedInt;
import us.hebi.quickbuf.RepeatedMessage;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;

/**
 * {@link GTSAMLocalizerResult} as a WPILib protobuf type, with everything the result holds. The poses are WPILib's own protobuf poses.
 * <p>
 * A message packed from a result carries every field, and unpacks as an equal result: every number bit for bit, and every pose of a
 * result the library decoded bit for bit too, since their rotations are ones WPILib's normalization leaves unchanged. A message without
 * a pose unpacks with the identity pose, one without an estimation report with none, and one whose covariance does not have its 36 values
 * as a result without a covariance: zeros, with {@code hasCovariance} false. An enum value that is missing, or that this
 * version of the library does not know, as in a log of a later version, unpacks as {@link Health#LOST} or
 * {@link FrameDecision#REJECTED_INVALID}, and an estimated quantity of such a kind is left out.
 */
public class GTSAMLocalizerResultProto implements Protobuf<GTSAMLocalizerResult, ProtobufGTSAMLocalizerResult> {
    private static final int COVARIANCE_ELEMENT_COUNT = GTSAMLocalizerResult.COVARIANCE_SIZE * GTSAMLocalizerResult.COVARIANCE_SIZE;

    @Override
    public Class<GTSAMLocalizerResult> getTypeClass() {
        return GTSAMLocalizerResult.class;
    }

    @Override
    public Descriptor getDescriptor() {
        return ProtobufGTSAMLocalizerResult.getDescriptor();
    }

    @Override
    public ProtobufGTSAMLocalizerResult createMessage() {
        return ProtobufGTSAMLocalizerResult.newInstance();
    }

    @Override
    public boolean isImmutable() {
        return true;
    }

    @Override
    public GTSAMLocalizerResult unpack(ProtobufGTSAMLocalizerResult message) {
        final Optional<EstimationReport> estimationReport = message.hasEstimationReport() ?
                Optional.of(EstimationReportProto.unpack(message.getEstimationReport())) : Optional.empty();
        final Health health = message.hasHealth() ? unpackHealth(message.getHealth()) : Health.LOST;
        final boolean hasCovariance = message.getHasCovariance() && message.getCovariance().length() == COVARIANCE_ELEMENT_COUNT;
        return new GTSAMLocalizerResult(message.getCycleId(), message.getHasPose(), message.getPoseTimeSeconds(),
                unpackPose(message.hasFieldToRobot(), message.getFieldToRobot()), hasCovariance, unpackCovariance(message),
                message.getCovarianceAgeSeconds(), message.getFieldXStandardDeviationMeters(), message.getFieldYStandardDeviationMeters(),
                message.getHeadingStandardDeviationRadians(), health, message.getSecondsSinceLastAcceptedFrame(),
                message.getIsFaulted(), message.getFaultMessage(), unpackFrameReports(message.getFrameReports()),
                unpackReinitEvents(message.getReinitEvents()), message.getReinitCount(), estimationReport,
                unpackInputProblemCounts(message.getInputProblemCounts()), message.getVariableCount(), message.getFactorCount(),
                unpackTurnedCameras(message.getTurnedCameras()));
    }

    @Override
    public void pack(ProtobufGTSAMLocalizerResult message, GTSAMLocalizerResult result) {
        // The lists below are added to the message, so whatever it held goes first.
        message.clearQuick();
        message.setCycleId(result.cycleID())
                .setHasPose(result.hasPose())
                .setPoseTimeSeconds(result.poseTimeSeconds())
                .setHasCovariance(result.hasCovariance())
                .setCovarianceAgeSeconds(result.covarianceAgeSeconds())
                .setFieldXStandardDeviationMeters(result.fieldXStandardDeviationMeters())
                .setFieldYStandardDeviationMeters(result.fieldYStandardDeviationMeters())
                .setHeadingStandardDeviationRadians(result.headingStandardDeviationRadians())
                .setHealth(packHealth(result.health()))
                .setSecondsSinceLastAcceptedFrame(result.secondsSinceLastAcceptedFrame())
                .setIsFaulted(result.isFaulted())
                .setFaultMessage(result.faultMessage() == null ? "" : result.faultMessage())
                .setReinitCount(result.reinitCount())
                .setVariableCount(result.variableCount())
                .setFactorCount(result.factorCount());
        Pose3d.proto.pack(message.getMutableFieldToRobot(), result.fieldToRobot());
        RepeatedValues.addAll(message.getMutableCovariance(), result.covariance());
        for (FrameReport report : result.frameReports())
            packFrameReport(message.getMutableFrameReports().next(), report);
        for (ReinitEvent event : result.reinitEvents())
            packReinitEvent(message.getMutableReinitEvents().next(), event);
        result.estimationReport().ifPresent(report -> EstimationReportProto.pack(message.getMutableEstimationReport(), report));
        packInputProblemCounts(message.getMutableInputProblemCounts(), result.inputProblemCounts());
        for (TurnedCamera camera : result.turnedCameras())
            message.getMutableTurnedCameras().next().setCameraId(camera.cameraID()).setTurnRadians(camera.turnRadians());
    }

    private static Pose3d unpackPose(boolean hasPose, edu.wpi.first.math.proto.Geometry3D.ProtobufPose3d message) {
        return hasPose ? Pose3d.proto.unpack(message) : Pose3d.kZero;
    }

    private static List<Double> unpackCovariance(ProtobufGTSAMLocalizerResult message) {
        if (message.getCovariance().length() != COVARIANCE_ELEMENT_COUNT)
            return Collections.nCopies(COVARIANCE_ELEMENT_COUNT, 0.0);
        return RepeatedValues.toList(message.getCovariance());
    }

    private static List<FrameReport> unpackFrameReports(RepeatedMessage<ProtobufFrameReport> messages) {
        final List<FrameReport> reports = new ArrayList<>(messages.length());
        for (ProtobufFrameReport message : messages)
            reports.add(unpackFrameReport(message));
        return Collections.unmodifiableList(reports);
    }

    private static FrameReport unpackFrameReport(ProtobufFrameReport message) {
        final FrameDecision decision = message.hasDecision() ? unpackFrameDecision(message.getDecision()) : FrameDecision.REJECTED_INVALID;
        return new FrameReport(message.getCameraId(), message.getCaptureTimeSeconds(), decision,
                message.getChiSquare(), message.getChiSquareThreshold(), message.getRmsPixelError(), RepeatedValues.toList(message.getTagIds()));
    }

    private static void packFrameReport(ProtobufFrameReport message, FrameReport report) {
        message.setCameraId(report.cameraID())
                .setCaptureTimeSeconds(report.captureTimeSeconds())
                .setDecision(packFrameDecision(report.decision()))
                .setChiSquare(report.chiSquare())
                .setChiSquareThreshold(report.chiSquareThreshold())
                .setRmsPixelError(report.rmsPixelError());
        final RepeatedInt tagIDs = message.getMutableTagIds();
        tagIDs.reserve(report.tagIDs().size());
        for (int tagID : report.tagIDs())
            tagIDs.add(tagID);
    }

    private static List<ReinitEvent> unpackReinitEvents(RepeatedMessage<ProtobufReinitEvent> messages) {
        final List<ReinitEvent> events = new ArrayList<>(messages.length());
        for (ProtobufReinitEvent message : messages)
            events.add(unpackReinitEvent(message));
        return Collections.unmodifiableList(events);
    }

    private static ReinitEvent unpackReinitEvent(ProtobufReinitEvent message) {
        final List<PoseCandidate> candidates = new ArrayList<>(message.getCandidates().length());
        for (ProtobufPoseCandidate candidate : message.getCandidates())
            candidates.add(unpackPoseCandidate(candidate));
        return new ReinitEvent(message.getTimeSeconds(), message.getWasRequested(), message.getHadPreviousPose(),
                unpackPose(message.hasPreviousPose(), message.getPreviousPose()), unpackPose(message.hasNewPose(), message.getNewPose()),
                message.getDistanceMeters(), message.getDistanceStandardDeviations(), message.getAgreeingCandidates(),
                message.getAgreeingCameras(), Collections.unmodifiableList(candidates), message.getIsHeadingCorrected(),
                message.getAcceptedFramesSincePreviousReinit(), message.getRejectedFramesSincePreviousReinit());
    }

    private static void packReinitEvent(ProtobufReinitEvent message, ReinitEvent event) {
        message.setTimeSeconds(event.timeSeconds())
                .setWasRequested(event.wasRequested())
                .setHadPreviousPose(event.hadPreviousPose())
                .setDistanceMeters(event.distanceMeters())
                .setDistanceStandardDeviations(event.distanceStandardDeviations())
                .setAgreeingCandidates(event.agreeingCandidates())
                .setAgreeingCameras(event.agreeingCameras())
                .setIsHeadingCorrected(event.isHeadingCorrected())
                .setAcceptedFramesSincePreviousReinit(event.acceptedFramesSincePreviousReinit())
                .setRejectedFramesSincePreviousReinit(event.rejectedFramesSincePreviousReinit());
        Pose3d.proto.pack(message.getMutablePreviousPose(), event.previousPose());
        Pose3d.proto.pack(message.getMutableNewPose(), event.newPose());
        for (PoseCandidate candidate : event.candidates())
            packPoseCandidate(message.getMutableCandidates().next(), candidate);
    }

    private static PoseCandidate unpackPoseCandidate(ProtobufPoseCandidate message) {
        return new PoseCandidate(message.getCameraId(), message.getTimeSeconds(), unpackPose(message.hasFieldToRobot(), message.getFieldToRobot()),
                message.getAmbiguity(), message.getTagCount());
    }

    private static void packPoseCandidate(ProtobufPoseCandidate message, PoseCandidate candidate) {
        message.setCameraId(candidate.cameraID())
                .setTimeSeconds(candidate.timeSeconds())
                .setAmbiguity(candidate.ambiguity())
                .setTagCount(candidate.tagCount());
        Pose3d.proto.pack(message.getMutableFieldToRobot(), candidate.fieldToRobot());
    }

    private static List<TurnedCamera> unpackTurnedCameras(RepeatedMessage<ProtobufTurnedCamera> messages) {
        final List<TurnedCamera> cameras = new ArrayList<>(messages.length());
        for (ProtobufTurnedCamera message : messages)
            cameras.add(new TurnedCamera(message.getCameraId(), message.getTurnRadians()));
        return Collections.unmodifiableList(cameras);
    }

    private static InputProblemCounts unpackInputProblemCounts(ProtobufInputProblemCounts message) {
        return new InputProblemCounts(message.getOdometry(), message.getResets(), message.getTagFrames(), message.getPoseCandidates(),
                message.getUnknownTags(), message.getOdometryGaps(), message.getOdometryTimeJumps());
    }

    private static void packInputProblemCounts(ProtobufInputProblemCounts message, InputProblemCounts counts) {
        message.setOdometry(counts.odometry())
                .setResets(counts.resets())
                .setTagFrames(counts.tagFrames())
                .setPoseCandidates(counts.poseCandidates())
                .setUnknownTags(counts.unknownTags())
                .setOdometryGaps(counts.odometryGaps())
                .setOdometryTimeJumps(counts.odometryTimeJumps());
    }

    private static ProtobufHealth packHealth(Health health) {
        return switch (health) {
            case OK -> ProtobufHealth.HEALTH_OK;
            case DEGRADED -> ProtobufHealth.HEALTH_DEGRADED;
            case LOST -> ProtobufHealth.HEALTH_LOST;
        };
    }

    private static Health unpackHealth(ProtobufHealth health) {
        return switch (health) {
            case HEALTH_OK -> Health.OK;
            case HEALTH_DEGRADED -> Health.DEGRADED;
            case HEALTH_LOST, HEALTH_UNKNOWN -> Health.LOST;
        };
    }

    private static ProtobufFrameDecision packFrameDecision(FrameDecision decision) {
        return switch (decision) {
            case ACCEPTED -> ProtobufFrameDecision.FRAME_DECISION_ACCEPTED;
            case REJECTED_CHI_SQUARE -> ProtobufFrameDecision.FRAME_DECISION_REJECTED_CHI_SQUARE;
            case REJECTED_TOO_OLD -> ProtobufFrameDecision.FRAME_DECISION_REJECTED_TOO_OLD;
            case REJECTED_TOO_NEW -> ProtobufFrameDecision.FRAME_DECISION_REJECTED_TOO_NEW;
            case REJECTED_NOT_INITIALIZED -> ProtobufFrameDecision.FRAME_DECISION_REJECTED_NOT_INITIALIZED;
            case REJECTED_UNKNOWN_CAMERA -> ProtobufFrameDecision.FRAME_DECISION_REJECTED_UNKNOWN_CAMERA;
            case REJECTED_NO_KNOWN_TAGS -> ProtobufFrameDecision.FRAME_DECISION_REJECTED_NO_KNOWN_TAGS;
            case REJECTED_OUT_OF_VIEW -> ProtobufFrameDecision.FRAME_DECISION_REJECTED_OUT_OF_VIEW;
            case REJECTED_INVALID -> ProtobufFrameDecision.FRAME_DECISION_REJECTED_INVALID;
        };
    }

    private static FrameDecision unpackFrameDecision(ProtobufFrameDecision decision) {
        return switch (decision) {
            case FRAME_DECISION_ACCEPTED -> FrameDecision.ACCEPTED;
            case FRAME_DECISION_REJECTED_CHI_SQUARE -> FrameDecision.REJECTED_CHI_SQUARE;
            case FRAME_DECISION_REJECTED_TOO_OLD -> FrameDecision.REJECTED_TOO_OLD;
            case FRAME_DECISION_REJECTED_TOO_NEW -> FrameDecision.REJECTED_TOO_NEW;
            case FRAME_DECISION_REJECTED_NOT_INITIALIZED -> FrameDecision.REJECTED_NOT_INITIALIZED;
            case FRAME_DECISION_REJECTED_UNKNOWN_CAMERA -> FrameDecision.REJECTED_UNKNOWN_CAMERA;
            case FRAME_DECISION_REJECTED_NO_KNOWN_TAGS -> FrameDecision.REJECTED_NO_KNOWN_TAGS;
            case FRAME_DECISION_REJECTED_OUT_OF_VIEW -> FrameDecision.REJECTED_OUT_OF_VIEW;
            case FRAME_DECISION_REJECTED_INVALID, FRAME_DECISION_UNKNOWN -> FrameDecision.REJECTED_INVALID;
        };
    }
}
