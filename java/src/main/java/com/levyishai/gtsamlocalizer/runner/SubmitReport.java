/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.runner;

/**
 * What happened to a submitted batch. With a solver thread it depends on how far behind the solver was; the status reports the same of the
 * latest batch ({@link RunnerStatus#wasLatestBatchDropped()} and {@link RunnerStatus#wasLatestVisionDropped()}), so a log of the status
 * holds it.
 *
 * @param wasVisionDropped whether the batch's tag frames and pose candidates were dropped because the solver had fallen behind. Its
 *                         odometry, resets and commands are kept
 * @param wasBatchDropped  whether the whole batch was dropped, because the solver's queue was full, the runner was closed, or the batch
 *                         could not be encoded. Only a batch dropped for a full queue still gets its reset, its reinitialization
 *                         request and its map freeze to the localizer, in the next batch the runner takes, so robot code does not give
 *                         them again
 */
public record SubmitReport(boolean wasVisionDropped, boolean wasBatchDropped) {
    /** The report of a batch that was taken whole. */
    static final SubmitReport TAKEN = new SubmitReport(false, false);
    /** The report of a batch that was dropped whole. */
    static final SubmitReport BATCH_DROPPED = new SubmitReport(false, true);
}
