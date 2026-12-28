/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.wireformat;

import com.levyishai.gtsamlocalizer.ResultBits;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.proto.Geometry3D.ProtobufPose3d;
import edu.wpi.first.util.protobuf.ProtobufBuffer;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The rotations of decoded poses are ones WPILib's normalization leaves unchanged, which is what makes a logged pose read back bit for bit.
 */
class CanonicalRotationTest {
    private static final int POSE_COUNT = 100_000;
    /** A few units in the last place of a quaternion's component. */
    private static final double TOLERANCE = 1e-15;

    private final ProtobufBuffer<Pose3d, ProtobufPose3d> buffer = ProtobufBuffer.create(Pose3d.proto);

    /**
     * @return a quaternion as the native side sends it: normalized there, so of a length within rounding of one. Every fourth one is close
     * to a rotation about the vertical axis alone, as a robot's on a flat floor is
     */
    private static Quaternion createNearUnitQuaternion(Random random, int index) {
        final double tilt = index % 4 == 0 ? 1e-4 : 1;
        final double w = random.nextGaussian(), x = tilt * random.nextGaussian(), y = tilt * random.nextGaussian(), z = random.nextGaussian();
        final double length = Math.sqrt(w * w + x * x + y * y + z * z);
        return new Quaternion(w / length, x / length, y / length, z / length);
    }

    private Pose3d roundTrip(Pose3d pose) throws IOException {
        final ByteBuffer packed = buffer.write(pose);
        final byte[] bytes = new byte[packed.position()];
        packed.position(0);
        packed.get(bytes);
        return buffer.read(bytes);
    }

    /**
     * Random poses, made as a decoded result's are, each packed and unpacked as a log and its replay do: every one comes back with the
     * same bits in its translation and its quaternion, and so does the pose read back a second time. The rotation is the quaternion's own
     * to within rounding.
     */
    @Test
    void randomPosesRoundTripBitForBit() throws IOException {
        final Random random = new Random(11905);
        int changedByAPlainRotation = 0;
        for (int i = 0; i < POSE_COUNT; i++) {
            final Quaternion quaternion = createNearUnitQuaternion(random, i);
            final Translation3d translation = new Translation3d(16 * random.nextDouble(), 8 * random.nextDouble(), random.nextGaussian());
            final Rotation3d rotation = CanonicalRotation.create(quaternion);
            final Pose3d pose = new Pose3d(translation, rotation);

            final Pose3d unpacked = roundTrip(pose);

            ResultBits.assertSameBits(pose, unpacked, "pose " + i);
            ResultBits.assertSameBits(pose, roundTrip(unpacked), "pose " + i + ", read back twice");
            assertTrue(CanonicalRotation.isNormalizationFixedPoint(rotation.getQuaternion()), "pose " + i);
            assertEquals(quaternion.getW(), rotation.getQuaternion().getW(), TOLERANCE);
            assertEquals(quaternion.getX(), rotation.getQuaternion().getX(), TOLERANCE);
            assertEquals(quaternion.getY(), rotation.getQuaternion().getY(), TOLERANCE);
            assertEquals(quaternion.getZ(), rotation.getQuaternion().getZ(), TOLERANCE);
            if (!CanonicalRotation.isNormalizationFixedPoint(new Rotation3d(quaternion).getQuaternion()))
                changedByAPlainRotation++;
        }
        // Without the canonical rotation, some thousands of these poses would come back with other bits, so the test has what to catch.
        assertTrue(changedByAPlainRotation > POSE_COUNT / 100, changedByAPlainRotation + " poses");
    }

    /**
     * Quaternions far from a length of one, which a result never holds, also end at a rotation that normalizing leaves unchanged.
     */
    @Test
    void quaternionsOfAnyLengthBecomeFixedPoints() {
        final Random random = new Random(254);
        for (int i = 0; i < POSE_COUNT; i++) {
            final double scale = Math.pow(10, 6 * random.nextDouble() - 3);
            final Quaternion quaternion = new Quaternion(scale * random.nextGaussian(), scale * random.nextGaussian(),
                    scale * random.nextGaussian(), scale * random.nextGaussian());

            final Quaternion canonical = CanonicalRotation.create(quaternion).getQuaternion();

            assertTrue(CanonicalRotation.isNormalizationFixedPoint(canonical), "quaternion " + i);
            assertEquals(1, canonical.norm(), TOLERANCE);
        }
    }

    @Test
    void exactRotationsAreKeptAsTheyAre() {
        for (Quaternion quaternion : new Quaternion[]{new Quaternion(1, 0, 0, 0), new Quaternion(0, 1, 0, 0), new Quaternion(0, 0, -1, 0),
                new Quaternion(0, 0, 0, 1), new Quaternion(0.5, 0.5, -0.5, 0.5)}) {
            final Quaternion canonical = CanonicalRotation.create(quaternion).getQuaternion();
            assertEquals(quaternion.getW(), canonical.getW());
            assertEquals(quaternion.getX(), canonical.getX());
            assertEquals(quaternion.getY(), canonical.getY());
            assertEquals(quaternion.getZ(), canonical.getZ());
        }
    }

    /**
     * A quaternion of zeros is no rotation, as WPILib has it, and one that is not finite does not loop.
     */
    @Test
    void quaternionsWithoutADirectionDoNotFail() {
        assertEquals(new Rotation3d(), CanonicalRotation.create(new Quaternion(0, 0, 0, 0)));
        assertTrue(Double.isNaN(CanonicalRotation.create(new Quaternion(Double.NaN, 0, 0, 1)).getQuaternion().getW()));
        assertTrue(Double.isNaN(CanonicalRotation.create(new Quaternion(Double.POSITIVE_INFINITY, 0, 0, 1)).getQuaternion().getW()));
    }
}
