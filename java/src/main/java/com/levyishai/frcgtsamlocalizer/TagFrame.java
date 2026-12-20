package com.levyishai.frcgtsamlocalizer;

import edu.wpi.first.math.geometry.Transform3d;

import java.util.List;

/**
 * One camera frame's detected tags.
 *
 * @param cameraID           the camera's ID in the config
 * @param captureTimeSeconds when the camera captured the frame, on the robot clock
 * @param tags               the detected tags, copied
 * @param robotToCamera      a different robot-to-camera pose for this frame only, for a camera that moves, or null for the configured one
 */
public record TagFrame(int cameraID, double captureTimeSeconds, List<TagObservation> tags, Transform3d robotToCamera) {
    public TagFrame {
        tags = List.copyOf(tags);
    }

    public TagFrame(int cameraID, double captureTimeSeconds, List<TagObservation> tags) {
        this(cameraID, captureTimeSeconds, tags, null);
    }
}
