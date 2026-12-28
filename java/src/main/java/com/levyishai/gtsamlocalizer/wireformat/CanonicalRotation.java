/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.wireformat;

import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;

/**
 * Makes the rotations of decoded poses ones that WPILib's own normalization leaves unchanged, to the last bit.
 * <p>
 * WPILib normalizes a quaternion whenever a rotation is made from one, as when a logged pose is read back, and normalizing a quaternion
 * that was already normalized can still change its last bits. A rotation made here is a fixed point of that normalization, so a pose
 * that is logged and read back, any number of times, is the same pose bit for bit, and a replay computes with the values the robot
 * computed with. The rotation differs from the quaternion's own by a few units in the last place at most.
 */
final class CanonicalRotation {
    /** How many times a quaternion is normalized again before its largest component is adjusted instead. */
    private static final int RENORMALIZATION_LIMIT = 3;
    /** How many times the largest component is moved by one unit in the last place. Three are enough for any quaternion tried. */
    private static final int ADJUSTMENT_LIMIT = 16;

    private CanonicalRotation() {
    }

    /**
     * @param quaternion a rotation's quaternion, of any length
     * @return the rotation, with a quaternion that WPILib's normalization leaves unchanged. A quaternion of zeros gives no rotation, as
     * WPILib has it, and one with a value that is not finite is normalized once
     */
    static Rotation3d create(Quaternion quaternion) {
        Quaternion canonical = quaternion.normalize();
        if (!isFinite(canonical))
            return new Rotation3d(canonical);
        for (int i = 0; i < RENORMALIZATION_LIMIT && !isNormalizationFixedPoint(canonical); i++)
            canonical = canonical.normalize();
        for (int i = 0; i < ADJUSTMENT_LIMIT && !isNormalizationFixedPoint(canonical); i++)
            canonical = adjustLargestComponent(canonical);
        return new Rotation3d(canonical);
    }

    /**
     * @return whether normalizing the quaternion gives the same bits
     */
    static boolean isNormalizationFixedPoint(Quaternion quaternion) {
        final Quaternion normalized = quaternion.normalize();
        return isSameBits(quaternion.getW(), normalized.getW()) && isSameBits(quaternion.getX(), normalized.getX()) &&
                isSameBits(quaternion.getY(), normalized.getY()) && isSameBits(quaternion.getZ(), normalized.getZ());
    }

    /**
     * Moves the component of the largest magnitude by one unit in the last place, toward a length of one. Normalizing leaves a quaternion
     * unchanged once its length rounds to exactly one, which repeated normalizing alone can step over forever.
     */
    private static Quaternion adjustLargestComponent(Quaternion quaternion) {
        final double[] components = {quaternion.getW(), quaternion.getX(), quaternion.getY(), quaternion.getZ()};
        int largest = 0;
        for (int i = 1; i < components.length; i++)
            if (Math.abs(components[i]) > Math.abs(components[largest]))
                largest = i;
        final boolean isTooLong = quaternion.dot(quaternion) > 1;
        final double towardLonger = Math.copySign(Double.POSITIVE_INFINITY, components[largest]);
        components[largest] = Math.nextAfter(components[largest], isTooLong ? 0 : towardLonger);
        return new Quaternion(components[0], components[1], components[2], components[3]);
    }

    private static boolean isFinite(Quaternion quaternion) {
        return Double.isFinite(quaternion.getW()) && Double.isFinite(quaternion.getX()) && Double.isFinite(quaternion.getY()) &&
                Double.isFinite(quaternion.getZ());
    }

    private static boolean isSameBits(double first, double second) {
        return Double.doubleToRawLongBits(first) == Double.doubleToRawLongBits(second);
    }
}
