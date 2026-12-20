package com.levyishai.frcgtsamlocalizer.result;

import com.levyishai.frcgtsamlocalizer.PoseCandidate;
import edu.wpi.first.math.geometry.Pose3d;

import java.util.List;

/**
 * A reinitialization, with the evidence behind it.
 *
 * @param distanceStandardDeviations        how far the new pose is from the graph's, in the graph's own standard deviations (x, y and
 *                                          heading together), or zero without a graph pose
 * @param candidates                        the agreeing candidates, as they arrived
 * @param isHeadingCorrected                whether the reinit changed the heading too, because the candidates disagreed with the gyro's
 *                                          heading persistently
 * @param acceptedFramesSincePreviousReinit the tag frames accepted since the previous reinit, or since the start
 */
public record ReinitEvent(double timeSeconds, boolean wasRequested, boolean hadPreviousPose, Pose3d previousPose, Pose3d newPose,
                          double distanceMeters, double distanceStandardDeviations, int agreeingCandidates, int agreeingCameras,
                          List<PoseCandidate> candidates, boolean isHeadingCorrected, int acceptedFramesSincePreviousReinit,
                          int rejectedFramesSincePreviousReinit) {
}
