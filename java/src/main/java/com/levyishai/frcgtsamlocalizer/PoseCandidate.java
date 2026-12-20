package com.levyishai.frcgtsamlocalizer;

import edu.wpi.first.math.geometry.Pose3d;

/**
 * A robot pose from a solve that does not use the localizer, such as PhotonVision's multi-tag result. Used only for reinitialization.
 */
public record PoseCandidate(int cameraID, double timeSeconds, Pose3d fieldToRobot, double ambiguity, int tagCount) {
}
