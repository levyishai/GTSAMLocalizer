package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;

import java.util.Arrays;
import java.util.Objects;

/**
 * A runner's state at one moment: the newest finished result, and everything {@link GTSAMFallbackPolicy} decides from. With AdvantageKit,
 * log it as an input every cycle; in replay, rebuild {@link #latestResult()} from {@link #latestResultMessage()} with
 * {@link com.levyishai.gtsamlocalizer.wireformat.WireFormat#decodeResult(byte[])}.
 *
 * @param latestResult            the newest finished result, or null before the first one since the localizer started
 * @param latestResultMessage     the same result as bytes of the binary format, or null with it. The array given to the constructor is
 *                                kept as it is, so it must not be changed afterwards; the accessor returns a new copy on every call
 * @param isStalled               whether a batch is waiting and has waited longer than the stall limit
 * @param isOverloaded            whether the solver's queue filled up and whole batches are being dropped; it clears once the queue drains
 *                                below the backlog limit
 * @param queueDepth              how many batches are waiting to be solved
 * @param meanSolveTimeSeconds    the mean time the recent solves took, in seconds, over up to the last 250 solves
 * @param p99SolveTimeSeconds     the 99th percentile of the same solve times, in seconds
 * @param maximumSolveTimeSeconds the longest of the same solve times, in seconds
 * @param droppedVisionCycleCount how many batches lost their tag frames and pose candidates since the runner was created
 * @param droppedBatchCount       how many whole batches were dropped since the runner was created
 * @param faultCode               a failure outside the native solver, or NONE
 * @param faultMessage            what failed, or an empty text
 * @param batchFileError          why writing the batch file failed, or an empty text
 */
public record RunnerStatus(GTSAMLocalizerResult latestResult, byte[] latestResultMessage, boolean isStalled, boolean isOverloaded, int queueDepth,
                           double meanSolveTimeSeconds, double p99SolveTimeSeconds, double maximumSolveTimeSeconds,
                           long droppedVisionCycleCount, long droppedBatchCount, FaultCode faultCode, String faultMessage,
                           String batchFileError) {
    /**
     * @return a copy of the result's bytes, made on every call, or null without a result
     */
    @Override
    public byte[] latestResultMessage() {
        return latestResultMessage == null ? null : latestResultMessage.clone();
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
                Objects.equals(latestResult, that.latestResult) && Arrays.equals(latestResultMessage, that.latestResultMessage) &&
                faultCode == that.faultCode && Objects.equals(faultMessage, that.faultMessage) &&
                Objects.equals(batchFileError, that.batchFileError);
    }

    @Override
    public int hashCode() {
        int result = Objects.hash(latestResult, isStalled, isOverloaded, queueDepth, meanSolveTimeSeconds, p99SolveTimeSeconds,
                maximumSolveTimeSeconds, droppedVisionCycleCount, droppedBatchCount, faultCode, faultMessage, batchFileError);
        result = 31 * result + Arrays.hashCode(latestResultMessage);
        return result;
    }
}
