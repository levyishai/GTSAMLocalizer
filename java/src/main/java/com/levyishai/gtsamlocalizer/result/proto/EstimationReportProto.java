/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.result.proto;

import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufEstimationReport;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufQuantityEstimate;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufQuantityKind;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufTagObservationStatistics;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.QuantityEstimate;
import com.levyishai.gtsamlocalizer.result.QuantityKind;
import com.levyishai.gtsamlocalizer.result.TagObservationStatistics;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.SortedMap;
import java.util.TreeMap;

/**
 * Packs and unpacks the estimation report inside a result's protobuf message.
 */
final class EstimationReportProto {
    private EstimationReportProto() {
    }

    /**
     * @param message an estimation report's message
     * @return the report, without the quantities whose kind is missing or is one this version of the library does not know. If a tag's
     * statistics appear more than once, the last ones are kept
     */
    static EstimationReport unpack(ProtobufEstimationReport message) {
        final List<QuantityEstimate> quantities = new ArrayList<>(message.getQuantities().length());
        for (ProtobufQuantityEstimate quantity : message.getQuantities())
            unpackQuantityKind(quantity).ifPresent(kind -> quantities.add(unpackQuantity(kind, quantity)));
        final SortedMap<Integer, TagObservationStatistics> tagStatistics = new TreeMap<>();
        for (ProtobufTagObservationStatistics statistics : message.getTagStatistics())
            tagStatistics.put(statistics.getTagId(), unpackTagStatistics(statistics));
        return new EstimationReport(message.getTimeSeconds(), Collections.unmodifiableList(quantities),
                Collections.unmodifiableSortedMap(tagStatistics));
    }

    /**
     * @param message the message to fill, which must be empty
     * @param report  the report to pack into it
     */
    static void pack(ProtobufEstimationReport message, EstimationReport report) {
        message.setTimeSeconds(report.timeSeconds());
        for (QuantityEstimate quantity : report.quantities())
            packQuantity(message.getMutableQuantities().next(), quantity);
        for (Map.Entry<Integer, TagObservationStatistics> statistics : report.tagStatistics().entrySet())
            packTagStatistics(message.getMutableTagStatistics().next(), statistics.getKey(), statistics.getValue());
    }

    private static QuantityEstimate unpackQuantity(QuantityKind kind, ProtobufQuantityEstimate message) {
        return new QuantityEstimate(kind, message.getId(), RepeatedValues.toList(message.getValue()),
                RepeatedValues.toList(message.getStartValue()), RepeatedValues.toList(message.getStandardDeviations()),
                RepeatedValues.toList(message.getPriorStandardDeviations()), message.getIsTightened());
    }

    private static void packQuantity(ProtobufQuantityEstimate message, QuantityEstimate quantity) {
        message.setKind(packQuantityKind(quantity.kind()))
                .setId(quantity.id())
                .setIsTightened(quantity.isTightened());
        RepeatedValues.addAll(message.getMutableValue(), quantity.value());
        RepeatedValues.addAll(message.getMutableStartValue(), quantity.startValue());
        RepeatedValues.addAll(message.getMutableStandardDeviations(), quantity.standardDeviations());
        RepeatedValues.addAll(message.getMutablePriorStandardDeviations(), quantity.priorStandardDeviations());
    }

    private static TagObservationStatistics unpackTagStatistics(ProtobufTagObservationStatistics message) {
        return new TagObservationStatistics(message.getFrameCount(), message.getMinimumDistanceMeters(), message.getMaximumDistanceMeters(),
                message.getMinimumViewAngleRadians(), message.getMaximumViewAngleRadians(), message.getRmsPixelError());
    }

    private static void packTagStatistics(ProtobufTagObservationStatistics message, int tagID, TagObservationStatistics statistics) {
        message.setTagId(tagID)
                .setFrameCount(statistics.frameCount())
                .setMinimumDistanceMeters(statistics.minimumDistanceMeters())
                .setMaximumDistanceMeters(statistics.maximumDistanceMeters())
                .setMinimumViewAngleRadians(statistics.minimumViewAngleRadians())
                .setMaximumViewAngleRadians(statistics.maximumViewAngleRadians())
                .setRmsPixelError(statistics.rmsPixelError());
    }

    private static ProtobufQuantityKind packQuantityKind(QuantityKind kind) {
        return switch (kind) {
            case TAG_POSE -> ProtobufQuantityKind.QUANTITY_KIND_TAG_POSE;
            case CAMERA_MOUNT -> ProtobufQuantityKind.QUANTITY_KIND_CAMERA_MOUNT;
            case CAMERA_INTRINSICS -> ProtobufQuantityKind.QUANTITY_KIND_CAMERA_INTRINSICS;
            case CAMERA_TIME_OFFSET -> ProtobufQuantityKind.QUANTITY_KIND_CAMERA_TIME_OFFSET;
            case ODOMETRY_SCALE -> ProtobufQuantityKind.QUANTITY_KIND_ODOMETRY_SCALE;
        };
    }

    private static Optional<QuantityKind> unpackQuantityKind(ProtobufQuantityEstimate message) {
        if (!message.hasKind())
            return Optional.empty();
        return switch (message.getKind()) {
            case QUANTITY_KIND_TAG_POSE -> Optional.of(QuantityKind.TAG_POSE);
            case QUANTITY_KIND_CAMERA_MOUNT -> Optional.of(QuantityKind.CAMERA_MOUNT);
            case QUANTITY_KIND_CAMERA_INTRINSICS -> Optional.of(QuantityKind.CAMERA_INTRINSICS);
            case QUANTITY_KIND_CAMERA_TIME_OFFSET -> Optional.of(QuantityKind.CAMERA_TIME_OFFSET);
            case QUANTITY_KIND_ODOMETRY_SCALE -> Optional.of(QuantityKind.ODOMETRY_SCALE);
            case QUANTITY_KIND_UNKNOWN -> Optional.empty();
        };
    }
}
