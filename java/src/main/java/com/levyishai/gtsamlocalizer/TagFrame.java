/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import edu.wpi.first.math.geometry.Transform3d;

import java.util.List;

/**
 * The tags one camera detected in one frame. Tags not in the config's layout are ignored. A frame without tags is ignored, so a caller can
 * pass every frame a camera produced.
 *
 * @param cameraID           the camera's ID, a key of {@link com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig#cameras}
 * @param captureTimeSeconds when the camera captured the frame, on the robot clock, in seconds, such as PhotonVision's result timestamp
 * @param tags               the detected tags, copied, each tag ID at most once
 * @param robotToCamera      the camera's pose on the robot for this frame only, for a camera that moves (on a turret, for example), or null
 *                           to use the configured one
 */
public record TagFrame(int cameraID, double captureTimeSeconds, List<TagObservation> tags, Transform3d robotToCamera) {
    /**
     * @param cameraID           the camera's ID in the config
     * @param captureTimeSeconds when the camera captured the frame, on the robot clock, in seconds
     * @param tags               the detected tags, copied
     * @param robotToCamera      the camera's pose on the robot for this frame only, or null to use the configured one
     */
    public TagFrame {
        tags = List.copyOf(tags);
    }

    /**
     * Creates a frame from a camera at its configured pose.
     *
     * @param cameraID           the camera's ID, a key of {@link com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig#cameras}
     * @param captureTimeSeconds when the camera captured the frame, on the robot clock, in seconds
     * @param tags               the detected tags, copied
     */
    public TagFrame(int cameraID, double captureTimeSeconds, List<TagObservation> tags) {
        this(cameraID, captureTimeSeconds, tags, null);
    }
}
