package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;

/**
 * A runner's state at one moment: the newest finished result, and everything {@link GTSAMFallbackPolicy} decides from. With AdvantageKit,
 * log it as an input every cycle; in replay, rebuild {@link #latestResult()} from {@link #latestResultMessage()} with
 * {@link com.levyishai.gtsamlocalizer.wireformat.WireFormat#decodeResult(byte[])}.
 *
 * @param latestResult            the newest finished result, or null before the first one since the localizer started
 * @param latestResultMessage     the same result as bytes of the binary format, or null with it. Do not modify the array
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
}
