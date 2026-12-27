#pragma once

#include "gtsamlocalizer/SwerveOdometryStepBuilder.h"

#include <cstddef>
#include <vector>

/**
 * A robot loop's swerve odometry samples, and the step fits made from them, as flat arrays of numbers: how they cross between the Java
 * library's GTSAMOdometryStepBuilder and the native step builder, once per robot loop, without a message to encode. The Java side
 * (NativeOdometryStepBuilder) writes and reads the same layouts.
 * <p>
 * Samples: per sample, the time, the gyro yaw's cosine and sine, the cosine and sine of the gyro yaw turned the other way, the pitch,
 * the roll and the horizontal acceleration (NaN when unknown), and then per module its drive distance and its steering angle with that
 * angle's cosine and sine. A sample the Java side could not read (a missing value, another number of modules) has a time of NaN.
 * <p>
 * Fits: the count of steps, the kinematic residual and the yaw mismatch of the newest step, whether a collision was detected in the
 * call (1 or 0), the counts of dropped samples and gyro jumps since the builder was created, and then per step its start and end times,
 * its twist (x, y, yaw), the wheel yaw change, the kinematic residual, the yaw mismatch, the collision and gyro jump flags (1 or 0),
 * the gyro's yaw change, and per module the change of its drive distance and its steering angle at the step's start and end.
 */
namespace gtsamlocalizer::SwerveStepArrays {
    constexpr size_t SAMPLE_HEADER_SIZE = 8;
    constexpr size_t MODULE_POSITION_SIZE = 4;
    constexpr size_t FITS_HEADER_SIZE = 6;
    constexpr size_t FIT_HEADER_SIZE = 11;
    constexpr size_t MODULE_READING_SIZE = 3;

    /** @return how many numbers one sample of a drive with this many modules takes */
    size_t getSampleSize(size_t moduleCount);

    /**
     * Reads samples into the given list, whose elements are reused, so a call of the size of the one before it allocates nothing.
     *
     * @param values      the samples' numbers
     * @param valueCount  how many numbers there are
     * @param sampleCount how many samples they hold
     * @param moduleCount the drive's module count
     * @param samples     set to the samples
     * @return whether the numbers hold that many samples
     */
    bool decodeSamples(const double *values, size_t valueCount, size_t sampleCount, size_t moduleCount, std::vector<SwerveOdometrySample> &samples);

    /**
     * @param builder the builder that made the fits, for the newest step's signals and the counts
     * @param fits    the fits of one call
     * @param values  set to the fits' numbers
     */
    void encodeFits(const SwerveOdometryStepBuilder &builder, const std::vector<SwerveStepFit> &fits, std::vector<double> &values);
}
