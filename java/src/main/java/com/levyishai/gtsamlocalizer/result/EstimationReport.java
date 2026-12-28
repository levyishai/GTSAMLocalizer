/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.result;

import java.util.List;
import java.util.SortedMap;

/**
 * The estimated quantities' current estimates, and how each tag has been seen, to review what the localizer learned.
 *
 * @param timeSeconds   the robot clock time of the report, in seconds
 * @param quantities    every estimated quantity's estimate
 * @param tagStatistics how each tag was seen in accepted frames, by tag ID
 */
public record EstimationReport(double timeSeconds, List<QuantityEstimate> quantities,
                               SortedMap<Integer, TagObservationStatistics> tagStatistics) {
}
