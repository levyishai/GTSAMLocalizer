/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufGTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

/**
 * Compares results bit for bit. Record equality is not enough for a test of determinism: WPILib compares poses with a tolerance.
 */
public final class ResultBits {
    private ResultBits() {
    }

    /**
     * Fails unless the results are the same in every bit of every value: their protobuf messages are the same bytes, and so are the
     * components of their poses.
     */
    public static void assertSameBits(GTSAMLocalizerResult expected, GTSAMLocalizerResult actual, String message) {
        assertEquals(expected, actual, message);
        assertSameBits(expected.fieldToRobot(), actual.fieldToRobot(), message);
        assertArrayEquals(pack(expected), pack(actual), message);
    }

    /**
     * Fails unless the poses' translations and quaternions are the same bits.
     */
    public static void assertSameBits(Pose3d expected, Pose3d actual, String message) {
        final Quaternion expectedQuaternion = expected.getRotation().getQuaternion(), actualQuaternion = actual.getRotation().getQuaternion();
        final double[] expectedValues = {expected.getX(), expected.getY(), expected.getZ(), expectedQuaternion.getW(), expectedQuaternion.getX(),
                expectedQuaternion.getY(), expectedQuaternion.getZ()};
        final double[] actualValues = {actual.getX(), actual.getY(), actual.getZ(), actualQuaternion.getW(), actualQuaternion.getX(),
                actualQuaternion.getY(), actualQuaternion.getZ()};
        for (int i = 0; i < expectedValues.length; i++)
            assertEquals(Double.doubleToRawLongBits(expectedValues[i]), Double.doubleToRawLongBits(actualValues[i]),
                    message + ": pose value " + i + ", " + expectedValues[i] + " and " + actualValues[i]);
    }

    /**
     * @return the result's protobuf message, as bytes
     */
    public static byte[] pack(GTSAMLocalizerResult result) {
        final ProtobufGTSAMLocalizerResult message = GTSAMLocalizerResult.proto.createMessage();
        GTSAMLocalizerResult.proto.pack(message, result);
        return message.toByteArray();
    }
}
