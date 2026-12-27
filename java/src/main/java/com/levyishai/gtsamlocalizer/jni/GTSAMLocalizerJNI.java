package com.levyishai.gtsamlocalizer.jni;

/**
 * The native library's functions. Most code uses {@link com.levyishai.gtsamlocalizer.GTSAMLocalizer} and
 * {@link com.levyishai.gtsamlocalizer.GTSAMOdometryStepBuilder} instead, which wrap these. Call {@link NativeLibrary#load()} first: until
 * it succeeds, any call throws an {@link UnsatisfiedLinkError}. Messages are byte arrays in the library's binary format (see
 * {@link com.levyishai.gtsamlocalizer.wireformat.WireFormat}), and texts are UTF-8 byte arrays. No function throws a native failure into
 * Java; each returns 0, null, false, an empty array, or a faulted result instead. Call the functions that take a handle from one thread at
 * a time, and never after the handle is destroyed.
 */
public final class GTSAMLocalizerJNI {
    private GTSAMLocalizerJNI() {
    }

    /**
     * @return the native library's version, which must equal the Java library's
     */
    public static native String getVersion();

    /**
     * Creates a localizer. A config the localizer cannot use gives a localizer whose results are faulted and say why. A map that cannot be
     * read gives a warning, and the localizer starts from the config's tags.
     *
     * @param configMessage a config message
     * @param mapMessage    a map message, whose text may be empty for no map
     * @return the new localizer's handle, or 0 if the config message cannot be read
     */
    public static native long create(byte[] configMessage, byte[] mapMessage);

    /**
     * Solves one batch.
     *
     * @param handle       a localizer's handle
     * @param batchMessage a batch message
     * @return the result message, which is a faulted result when the batch message cannot be read or the native code failed, or null if
     * even that could not be made
     */
    public static native byte[] process(long handle, byte[] batchMessage);

    /**
     * @param handle a localizer's handle
     * @return the map's text, an empty array when the localizer is faulted, or null if the export failed
     */
    public static native byte[] exportMap(long handle);

    /**
     * @param handle a localizer's handle
     * @return the map's tags as WPILib AprilTagFieldLayout JSON, an empty array when the localizer is faulted, or null if the export failed
     */
    public static native byte[] exportLayoutJson(long handle);

    /**
     * @param handle a localizer's handle
     * @return every quantity's start value, estimate and standard deviations as JSON, an empty array when the localizer is faulted, or null
     * if the export failed
     */
    public static native byte[] exportCalibrationJson(long handle);

    /**
     * @param handle a localizer's handle
     * @return a result message that holds only the estimation report now, regardless of the config's report interval, or null if it failed
     */
    public static native byte[] createEstimationReport(long handle);

    /**
     * @param handle a localizer's handle
     * @return the warnings about the config and the map, one per line, or null if they could not be read
     */
    public static native byte[] getWarnings(long handle);

    /**
     * For tests: makes the next process call fail inside the native code, which must give a faulted result.
     *
     * @param handle a localizer's handle
     */
    public static native void injectNativeFault(long handle);

    /**
     * Frees a localizer. Its handle must not be used afterwards.
     *
     * @param handle a localizer's handle
     */
    public static native void destroy(long handle);

    /**
     * Creates a swerve step builder.
     *
     * @param moduleLocations   the modules' locations relative to the robot's center, as an x and a y per module, in meters
     * @param forwardKinematics the matrix that gives the chassis twist from the modules' displacements, as 3 rows of two values per
     *                          module, row by row, or an empty array for the pseudo-inverse the native library calculates
     * @param configValues      every field of {@link com.levyishai.gtsamlocalizer.config.OdometryStepConfig}, in the order the fields are
     *                          declared in, a flag as 1 or 0
     * @return the new builder's handle, or 0 if the module locations, the matrix or the config cannot be used
     */
    public static native long createSwerveStepBuilder(double[] moduleLocations, double[] forwardKinematics, double[] configValues);

    /**
     * Fits the steps between consecutive samples, including the step from the previous call's last sample: everything of a step but the
     * pose at the end of its twist and its standard deviations.
     *
     * @param handle       a swerve step builder's handle
     * @param configValues the config's values now, as {@link #createSwerveStepBuilder} takes them; they apply from this call on
     * @param sampleValues the samples: per sample, the time, the gyro yaw's cosine and sine, the cosine and sine of the gyro yaw turned
     *                     the other way, the pitch, the roll and the horizontal acceleration (NaN when unknown), and then per module its
     *                     drive distance and its steering angle with that angle's cosine and sine. A time of NaN marks a sample to drop.
     *                     The array may be longer than the samples need
     * @param sampleCount  how many samples the array holds
     * @return the count of steps, the kinematic residual and the yaw mismatch of the newest step, whether a collision was detected in
     * the call (1 or 0), the counts of dropped samples and gyro jumps since the builder was created, and then per step its start and end
     * times, its twist (x, y, yaw), the wheel yaw change, the kinematic residual, the yaw mismatch, the collision and gyro jump flags (1
     * or 0), the gyro's yaw change, and per module the change of its drive distance and its steering angle at the step's start and end;
     * or null if the builder does not exist, an array cannot be read or the native code failed
     */
    public static native double[] fitSwerveSteps(long handle, double[] configValues, double[] sampleValues, int sampleCount);

    /**
     * Notes that the gyro is about to be set.
     *
     * @param handle       a swerve step builder's handle
     * @param configValues the config's values now, as {@link #createSwerveStepBuilder} takes them
     * @param timeSeconds  the time the gyro is set, on the robot clock; a time that is not finite is ignored
     * @return whether the builder exists and took the note
     */
    public static native boolean expectSwerveGyroJump(long handle, double[] configValues, double timeSeconds);

    /**
     * Frees a swerve step builder. Its handle must not be used afterwards.
     *
     * @param handle a swerve step builder's handle
     */
    public static native void destroySwerveStepBuilder(long handle);
}
