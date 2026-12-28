/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.runner.proto.RunnerStatusProto;
import edu.wpi.first.util.protobuf.ProtobufSerializable;

import java.util.Objects;

/**
 * A runner's state at one moment: the newest finished result, and everything {@link GTSAMFallbackPolicy} decides from.
 * <p>
 * It is a WPILib protobuf type, with the whole result inside, so anything that logs or publishes WPILib's serializable types takes it as
 * one value. With AdvantageKit, make it one field of the inputs, starting as {@link #EMPTY}: a replay then reads the same status back,
 * result included.
 * <p>
 * It is a class with a record's methods, not a record: AdvantageKit logs a record field by field, which the result inside does not
 * allow, and cannot tell which way to log a record that is also a WPILib serializable type.
 */
public final class RunnerStatus implements ProtobufSerializable {
    /** The status of a runner that has done nothing yet: no result, no fault, and nothing waiting or dropped. */
    public static final RunnerStatus EMPTY = new RunnerStatus(null, false, false, 0, 0, 0, 0, 0, 0, FaultCode.NONE, "", "", false, false);
    /** The status as a WPILib protobuf type. */
    public static final RunnerStatusProto proto = new RunnerStatusProto();

    private final GTSAMLocalizerResult latestResult;
    private final boolean isStalled, isOverloaded;
    private final int queueDepth;
    private final double meanSolveTimeSeconds, p99SolveTimeSeconds, maximumSolveTimeSeconds;
    private final long droppedVisionCycleCount, droppedBatchCount;
    private final FaultCode faultCode;
    private final String faultMessage, batchFileError;
    private final boolean wasLatestBatchDropped, wasLatestVisionDropped;

    /**
     * @param latestResult            the newest finished result, or null before the first one since the localizer started
     * @param isStalled               whether a batch is waiting and has waited longer than the stall limit
     * @param isOverloaded            whether the solver's queue filled up and whole batches are being dropped; it clears once the queue
     *                                drains below the backlog limit
     * @param queueDepth              how many batches are waiting to be solved
     * @param meanSolveTimeSeconds    the mean time the recent solves took, in seconds, over up to the last 250 solves
     * @param p99SolveTimeSeconds     the 99th percentile of the same solve times, in seconds
     * @param maximumSolveTimeSeconds the longest of the same solve times, in seconds
     * @param droppedVisionCycleCount how many batches lost their tag frames and pose candidates since the runner was created
     * @param droppedBatchCount       how many whole batches were dropped since the runner was created
     * @param faultCode               a failure outside the native solver, or NONE
     * @param faultMessage            what failed, or an empty text
     * @param batchFileError          why writing the batch file failed, or an empty text
     * @param wasLatestBatchDropped   whether the batch submitted last was dropped whole, as its {@link SubmitReport#wasBatchDropped()}
     *                                said; false before the first batch
     * @param wasLatestVisionDropped  whether the batch submitted last lost its tag frames and pose candidates, as its
     *                                {@link SubmitReport#wasVisionDropped()} said; false before the first batch
     */
    public RunnerStatus(GTSAMLocalizerResult latestResult, boolean isStalled, boolean isOverloaded, int queueDepth, double meanSolveTimeSeconds,
                        double p99SolveTimeSeconds, double maximumSolveTimeSeconds, long droppedVisionCycleCount, long droppedBatchCount,
                        FaultCode faultCode, String faultMessage, String batchFileError, boolean wasLatestBatchDropped,
                        boolean wasLatestVisionDropped) {
        this.latestResult = latestResult;
        this.isStalled = isStalled;
        this.isOverloaded = isOverloaded;
        this.queueDepth = queueDepth;
        this.meanSolveTimeSeconds = meanSolveTimeSeconds;
        this.p99SolveTimeSeconds = p99SolveTimeSeconds;
        this.maximumSolveTimeSeconds = maximumSolveTimeSeconds;
        this.droppedVisionCycleCount = droppedVisionCycleCount;
        this.droppedBatchCount = droppedBatchCount;
        this.faultCode = faultCode;
        this.faultMessage = faultMessage;
        this.batchFileError = batchFileError;
        this.wasLatestBatchDropped = wasLatestBatchDropped;
        this.wasLatestVisionDropped = wasLatestVisionDropped;
    }

    /**
     * @return the newest finished result, or null before the first one since the localizer started
     */
    public GTSAMLocalizerResult latestResult() {
        return latestResult;
    }

    /**
     * @return whether a batch is waiting and has waited longer than the stall limit
     */
    public boolean isStalled() {
        return isStalled;
    }

    /**
     * @return whether the solver's queue filled up and whole batches are being dropped; it clears once the queue drains below the backlog
     * limit
     */
    public boolean isOverloaded() {
        return isOverloaded;
    }

    /**
     * @return how many batches are waiting to be solved
     */
    public int queueDepth() {
        return queueDepth;
    }

    /**
     * @return the mean time the recent solves took, in seconds, over up to the last 250 solves
     */
    public double meanSolveTimeSeconds() {
        return meanSolveTimeSeconds;
    }

    /**
     * @return the 99th percentile of the recent solve times, in seconds
     */
    public double p99SolveTimeSeconds() {
        return p99SolveTimeSeconds;
    }

    /**
     * @return the longest of the recent solve times, in seconds
     */
    public double maximumSolveTimeSeconds() {
        return maximumSolveTimeSeconds;
    }

    /**
     * @return how many batches lost their tag frames and pose candidates since the runner was created
     */
    public long droppedVisionCycleCount() {
        return droppedVisionCycleCount;
    }

    /**
     * @return how many whole batches were dropped since the runner was created
     */
    public long droppedBatchCount() {
        return droppedBatchCount;
    }

    /**
     * @return a failure outside the native solver, or NONE
     */
    public FaultCode faultCode() {
        return faultCode;
    }

    /**
     * @return what failed, or an empty text
     */
    public String faultMessage() {
        return faultMessage;
    }

    /**
     * @return why writing the batch file failed, or an empty text
     */
    public String batchFileError() {
        return batchFileError;
    }

    /**
     * @return whether the batch submitted last was dropped whole, as its {@link SubmitReport#wasBatchDropped()} said; false before the first
     * batch
     */
    public boolean wasLatestBatchDropped() {
        return wasLatestBatchDropped;
    }

    /**
     * @return whether the batch submitted last lost its tag frames and pose candidates, as its {@link SubmitReport#wasVisionDropped()} said;
     * false before the first batch
     */
    public boolean wasLatestVisionDropped() {
        return wasLatestVisionDropped;
    }

    @Override
    public boolean equals(Object other) {
        if (this == other)
            return true;
        if (!(other instanceof RunnerStatus that))
            return false;
        return isStalled == that.isStalled && isOverloaded == that.isOverloaded && queueDepth == that.queueDepth &&
                Double.compare(meanSolveTimeSeconds, that.meanSolveTimeSeconds) == 0 &&
                Double.compare(p99SolveTimeSeconds, that.p99SolveTimeSeconds) == 0 &&
                Double.compare(maximumSolveTimeSeconds, that.maximumSolveTimeSeconds) == 0 &&
                droppedVisionCycleCount == that.droppedVisionCycleCount && droppedBatchCount == that.droppedBatchCount &&
                wasLatestBatchDropped == that.wasLatestBatchDropped && wasLatestVisionDropped == that.wasLatestVisionDropped &&
                faultCode == that.faultCode && Objects.equals(latestResult, that.latestResult) &&
                Objects.equals(faultMessage, that.faultMessage) && Objects.equals(batchFileError, that.batchFileError);
    }

    @Override
    public int hashCode() {
        return Objects.hash(latestResult, isStalled, isOverloaded, queueDepth, meanSolveTimeSeconds, p99SolveTimeSeconds,
                maximumSolveTimeSeconds, droppedVisionCycleCount, droppedBatchCount, faultCode, faultMessage, batchFileError,
                wasLatestBatchDropped, wasLatestVisionDropped);
    }

    @Override
    public String toString() {
        return "RunnerStatus[latestResult=" + latestResult + ", isStalled=" + isStalled + ", isOverloaded=" + isOverloaded + ", queueDepth=" +
                queueDepth + ", meanSolveTimeSeconds=" + meanSolveTimeSeconds + ", p99SolveTimeSeconds=" + p99SolveTimeSeconds +
                ", maximumSolveTimeSeconds=" + maximumSolveTimeSeconds + ", droppedVisionCycleCount=" + droppedVisionCycleCount +
                ", droppedBatchCount=" + droppedBatchCount + ", faultCode=" + faultCode + ", faultMessage=" + faultMessage +
                ", batchFileError=" + batchFileError + ", wasLatestBatchDropped=" + wasLatestBatchDropped + ", wasLatestVisionDropped=" +
                wasLatestVisionDropped + "]";
    }
}
