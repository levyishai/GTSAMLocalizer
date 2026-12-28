/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufRunnerStatus;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.runner.FaultCode;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;
import edu.wpi.first.util.protobuf.ProtobufBuffer;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.List;

/**
 * Measures the status as a protobuf message, run by hand (gradlew measureStatusProtobuf): the bytes per status over the native tests'
 * simulator run, next to the binary format's bytes for the same results, and the time to pack a status into bytes and to unpack it, as a
 * logger does every cycle.
 */
public final class StatusProtobufMeasurement {
    private static final int WARMUP_ROUNDS = 200, MEASURED_ROUNDS = 500;

    private StatusProtobufMeasurement() {
    }

    public static void main(String[] arguments) throws IOException {
        final List<byte[]> resultMessages = TestFiles.readBatchFileMessages(TestFiles.getTestOutputPath("simulator-run.results"));
        final List<RunnerStatus> statuses = new ArrayList<>();
        for (byte[] resultMessage : resultMessages)
            statuses.add(createStatus(WireFormat.decodeResult(resultMessage)));
        final ProtobufBuffer<RunnerStatus, ProtobufRunnerStatus> buffer = ProtobufBuffer.create(RunnerStatus.proto);
        final List<byte[]> packedStatuses = new ArrayList<>();
        for (RunnerStatus status : statuses)
            packedStatuses.add(toBytes(buffer.write(status)));

        printSizes("protobuf status", packedStatuses);
        printSizes("binary format result", resultMessages);
        printSizes("protobuf status with frame reports", filter(packedStatuses, statuses, true));
        printSizes("protobuf status with an estimation report", filter(packedStatuses, statuses, false));
        System.out.printf("a status without a result: %d bytes%n", toBytes(buffer.write(RunnerStatus.EMPTY)).length);

        for (int round = 0; round < WARMUP_ROUNDS; round++)
            runRound(buffer, statuses, packedStatuses);
        long packNanos = 0, unpackNanos = 0;
        for (int round = 0; round < MEASURED_ROUNDS; round++) {
            final long[] nanos = runRound(buffer, statuses, packedStatuses);
            packNanos += nanos[0];
            unpackNanos += nanos[1];
        }
        final double statusCount = (double) MEASURED_ROUNDS * statuses.size();
        System.out.printf("pack: %.2f microseconds per status; unpack: %.2f microseconds per status (%d statuses, %d rounds)%n",
                packNanos / statusCount / 1e3, unpackNanos / statusCount / 1e3, statuses.size(), MEASURED_ROUNDS);
    }

    private static RunnerStatus createStatus(GTSAMLocalizerResult result) {
        return new RunnerStatus(result, false, false, 1, 0.0041, 0.0093, 0.0127, 3, 1, FaultCode.NONE, "", "", false, false);
    }

    private static byte[] toBytes(ByteBuffer buffer) {
        final byte[] bytes = new byte[buffer.position()];
        buffer.position(0);
        buffer.get(bytes);
        return bytes;
    }

    /**
     * @return the packed statuses whose results have frame reports, or those whose results have an estimation report
     */
    private static List<byte[]> filter(List<byte[]> packedStatuses, List<RunnerStatus> statuses, boolean shouldHaveFrameReports) {
        final List<byte[]> filtered = new ArrayList<>();
        for (int i = 0; i < statuses.size(); i++) {
            final GTSAMLocalizerResult result = statuses.get(i).latestResult();
            if (shouldHaveFrameReports ? !result.frameReports().isEmpty() : result.estimationReport().isPresent())
                filtered.add(packedStatuses.get(i));
        }
        return filtered;
    }

    private static void printSizes(String name, List<byte[]> messages) {
        final int minimum = messages.stream().mapToInt(message -> message.length).min().orElse(0);
        final int maximum = messages.stream().mapToInt(message -> message.length).max().orElse(0);
        final double mean = messages.stream().mapToInt(message -> message.length).average().orElse(0);
        System.out.printf("%s: %d messages, %d to %d bytes, mean %.0f%n", name, messages.size(), minimum, maximum, mean);
    }

    /**
     * @return the nanoseconds packing every status took, then those unpacking every one took
     */
    private static long[] runRound(ProtobufBuffer<RunnerStatus, ProtobufRunnerStatus> buffer, List<RunnerStatus> statuses,
                                   List<byte[]> packedStatuses) throws IOException {
        long sizeSum = 0;
        final long packStartNanos = System.nanoTime();
        for (RunnerStatus status : statuses)
            sizeSum += buffer.write(status).position();
        final long unpackStartNanos = System.nanoTime();
        for (byte[] packedStatus : packedStatuses)
            sizeSum += buffer.read(packedStatus).queueDepth();
        final long endNanos = System.nanoTime();
        if (sizeSum == 0)
            throw new IllegalStateException("Nothing was packed");
        return new long[]{unpackStartNanos - packStartNanos, endNanos - unpackStartNanos};
    }
}
