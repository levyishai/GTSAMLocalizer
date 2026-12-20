package com.levyishai.frcgtsamlocalizer.result;

import java.util.List;
import java.util.SortedMap;

/**
 * Every estimated quantity's estimate, and how each tag was seen.
 *
 * @param tagStatistics the statistics by tag ID
 */
public record EstimationReport(double timeSeconds, List<QuantityEstimate> quantities, SortedMap<Integer, TagObservationStatistics> tagStatistics) {
}
