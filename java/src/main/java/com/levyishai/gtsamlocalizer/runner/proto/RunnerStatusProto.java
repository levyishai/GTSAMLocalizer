/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.runner.proto;

import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufFaultCode;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufRunnerStatus;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.runner.FaultCode;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import edu.wpi.first.util.protobuf.Protobuf;
import us.hebi.quickbuf.Descriptors.Descriptor;

/**
 * {@link RunnerStatus} as a WPILib protobuf type, with its result inside. A status without a result has no result in its message.
 * <p>
 * A fault code that is missing, or that this version of the library does not know, as in a log of a later version, unpacks as
 * {@link FaultCode#UNEXPECTED_EXCEPTION}, and a text that is null packs as an empty one.
 */
public class RunnerStatusProto implements Protobuf<RunnerStatus, ProtobufRunnerStatus> {
    @Override
    public Class<RunnerStatus> getTypeClass() {
        return RunnerStatus.class;
    }

    @Override
    public Descriptor getDescriptor() {
        return ProtobufRunnerStatus.getDescriptor();
    }

    @Override
    public ProtobufRunnerStatus createMessage() {
        return ProtobufRunnerStatus.newInstance();
    }

    @Override
    public boolean isImmutable() {
        return true;
    }

    @Override
    public RunnerStatus unpack(ProtobufRunnerStatus message) {
        final GTSAMLocalizerResult latestResult = message.hasLatestResult() ? GTSAMLocalizerResult.proto.unpack(message.getLatestResult()) : null;
        final FaultCode faultCode = message.hasFaultCode() ? unpackFaultCode(message.getFaultCode()) : FaultCode.UNEXPECTED_EXCEPTION;
        return new RunnerStatus(latestResult, message.getIsStalled(), message.getIsOverloaded(), message.getQueueDepth(),
                message.getMeanSolveTimeSeconds(), message.getP99SolveTimeSeconds(), message.getMaximumSolveTimeSeconds(),
                message.getDroppedVisionCycleCount(), message.getDroppedBatchCount(), faultCode,
                message.getFaultMessage(), message.getBatchFileError(), message.getWasLatestBatchDropped(),
                message.getWasLatestVisionDropped());
    }

    @Override
    public void pack(ProtobufRunnerStatus message, RunnerStatus status) {
        // A status without a result must not keep the result the message held.
        message.clearQuick();
        if (status.latestResult() != null)
            GTSAMLocalizerResult.proto.pack(message.getMutableLatestResult(), status.latestResult());
        message.setIsStalled(status.isStalled())
                .setIsOverloaded(status.isOverloaded())
                .setQueueDepth(status.queueDepth())
                .setMeanSolveTimeSeconds(status.meanSolveTimeSeconds())
                .setP99SolveTimeSeconds(status.p99SolveTimeSeconds())
                .setMaximumSolveTimeSeconds(status.maximumSolveTimeSeconds())
                .setDroppedVisionCycleCount(status.droppedVisionCycleCount())
                .setDroppedBatchCount(status.droppedBatchCount())
                .setFaultCode(packFaultCode(status.faultCode()))
                .setFaultMessage(status.faultMessage() == null ? "" : status.faultMessage())
                .setBatchFileError(status.batchFileError() == null ? "" : status.batchFileError())
                .setWasLatestBatchDropped(status.wasLatestBatchDropped())
                .setWasLatestVisionDropped(status.wasLatestVisionDropped());
    }

    private static ProtobufFaultCode packFaultCode(FaultCode faultCode) {
        return switch (faultCode) {
            case NONE -> ProtobufFaultCode.FAULT_CODE_NONE;
            case NATIVE_LIBRARY_UNAVAILABLE -> ProtobufFaultCode.FAULT_CODE_NATIVE_LIBRARY_UNAVAILABLE;
            case CREATE_FAILED -> ProtobufFaultCode.FAULT_CODE_CREATE_FAILED;
            case NATIVE_CALL_FAILED -> ProtobufFaultCode.FAULT_CODE_NATIVE_CALL_FAILED;
            case UNEXPECTED_EXCEPTION -> ProtobufFaultCode.FAULT_CODE_UNEXPECTED_EXCEPTION;
        };
    }

    private static FaultCode unpackFaultCode(ProtobufFaultCode faultCode) {
        return switch (faultCode) {
            case FAULT_CODE_NONE -> FaultCode.NONE;
            case FAULT_CODE_NATIVE_LIBRARY_UNAVAILABLE -> FaultCode.NATIVE_LIBRARY_UNAVAILABLE;
            case FAULT_CODE_CREATE_FAILED -> FaultCode.CREATE_FAILED;
            case FAULT_CODE_NATIVE_CALL_FAILED -> FaultCode.NATIVE_CALL_FAILED;
            case FAULT_CODE_UNEXPECTED_EXCEPTION, FAULT_CODE_UNKNOWN -> FaultCode.UNEXPECTED_EXCEPTION;
        };
    }
}
