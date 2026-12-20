package com.levyishai.frcgtsamlocalizer.config;

/**
 * Reinitialization settings: when agreeing pose candidates rebuild the graph.
 */
public class ReinitConfig {
    /** The switch for rebuilding the graph from agreeing candidates, also used for a kidnapped start. */
    public boolean isRewindAndReplayEnabled = true;
    /** Batches kept for rewind and replay. */
    public double rewindBufferSeconds = 5.0;
    /** Candidates older than this are forgotten. */
    public double candidateWindowSeconds = 1.0;
    /** Candidates agree when they are within these distances of each other, after moving them to the same time with odometry. */
    public double agreementDistanceMeters = 0.10;
    public double agreementAngleRadians = 2 * Math.PI / 180;
    /** A reinit needs this many agreeing candidates, or agreeing candidates from at least two cameras. */
    public int minimumAgreeingCandidates = 3;
    /** A single-tag candidate is only trusted below this ambiguity. */
    public double maximumSingleTagAmbiguity = 0.2;
    /** A single-tag candidate is only trusted when its heading is this close to the graph's (gyro) heading. */
    public double singleTagHeadingToleranceRadians = 10 * Math.PI / 180;
    /** A candidate with its frame is only trusted if its camera was at most this far from the frame's tags, on average. */
    public double maximumCandidateTagDistanceMeters = 5.0;
    /** ...and if the frame's corners, projected from the candidate's pose on the floor, land at most this far away (RMS, in pixels). */
    public double maximumCandidateReprojectionErrorPixels = 50;
    /** A reinit takes the candidates' heading only when they disagree with the gyro's by this much, over at least this long. */
    public double headingCorrectionMinimumAngleRadians = 15 * Math.PI / 180;
    public double headingCorrectionMinimumSpanSeconds = 0.5;
    /** The minimum time between two reinitializations. */
    public double cooldownSeconds = 2.0;
    /** The standard deviations of the prior a reinit puts on the candidate pose. */
    public double positionStandardDeviationMeters = 0.05;
    public double headingStandardDeviationRadians = 0.05;
}
