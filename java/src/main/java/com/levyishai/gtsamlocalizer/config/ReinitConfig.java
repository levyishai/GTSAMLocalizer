package com.levyishai.gtsamlocalizer.config;

/**
 * When and how the localizer reinitializes: it rebuilds its estimate from pose candidates that agree with each other. This recovers a lost
 * localizer, and gives a first pose to one that starts without a reset. It runs only while the localizer is LOST, while the frames keep
 * contradicting its pose ({@link #contradictionSeconds}), or when a batch requests it.
 */
public class ReinitConfig {
    /** Whether reinitialization is on. It rewinds the buffered batches and replays them from the agreeing candidates' pose. */
    public boolean isEnabled = true;
    /** How many seconds of batches are kept for the replay. */
    public double rewindBufferSeconds = 5.0;
    /** Candidates older than this, in seconds, are forgotten. */
    public double candidateWindowSeconds = 1.0;
    /** Candidates agree when, moved to the same time with odometry, their positions are within this distance, in meters... */
    public double agreementDistanceMeters = 0.10;
    /** ...and their headings within this angle, in radians. */
    public double agreementAngleRadians = 2 * Math.PI / 180;
    /** A reinitialization needs this many agreeing candidates, or two agreeing candidates from at least two cameras. */
    public int minimumAgreeingCandidates = 3;
    /** A single-tag candidate is trusted only below this ambiguity. */
    public double maximumSingleTagAmbiguity = 0.2;
    /**
     * A single-tag candidate is trusted only when its heading is within this angle of the localizer's (gyro) heading, in radians, which
     * rejects the flipped one of a single tag's two possible solutions. The candidate then takes that heading, since a single tag shows where
     * the robot is far better than which way it faces.
     */
    public double singleTagHeadingToleranceRadians = 10 * Math.PI / 180;
    /**
     * When a candidate's frame is in the same batch (the same camera and capture time), the candidate is trusted only if its camera was at
     * most this far from the frame's tags on average, in meters...
     */
    public double maximumCandidateTagDistanceMeters = 5.0;
    /** ...and the frame's corners, projected from the candidate's pose on the floor, land at most this far off, as an RMS in pixels. */
    public double maximumCandidateReprojectionErrorPixels = 50;
    /**
     * A reinitialization keeps the localizer's (gyro) heading, unless the agreeing candidates disagree with it by more than this angle, in
     * radians...
     */
    public double headingCorrectionMinimumAngleRadians = 15 * Math.PI / 180;
    /** ...and were captured over at least this long, in seconds; then it takes the candidates' heading. */
    public double headingCorrectionMinimumSpanSeconds = 0.5;
    /** The shortest time between two reinitializations, in seconds. */
    public double cooldownSeconds = 2.0;
    /**
     * A localizer that has a pose also reinitializes before it is LOST, once it accepted no frame for this long, in seconds, while the
     * cameras kept seeing tags where the pose does not expect them, as after a push the odometry did not see, or wheels that turned without
     * moving the robot. One tag is enough, since that is often all a camera sees, so a tag that was moved by more than the gate allows takes
     * the pose with it while it is the only one in sight. A value of {@link GTSAMLocalizerConfig#lostAfterSeconds} or more turns it off.
     */
    public double contradictionSeconds = 0.5;
    /** The standard deviation, in meters, of the prior a reinitialization puts on the new pose's position. */
    public double positionStandardDeviationMeters = 0.05;
    /** The standard deviation, in radians, of the prior a reinitialization puts on the new pose's heading. */
    public double headingStandardDeviationRadians = 0.05;
}
