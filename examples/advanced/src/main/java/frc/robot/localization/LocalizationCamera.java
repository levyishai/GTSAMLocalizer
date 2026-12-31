package frc.robot.localization;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.PoseCandidate;
import com.levyishai.gtsamlocalizer.TagFrame;
import com.levyishai.gtsamlocalizer.TagObservation;
import com.levyishai.gtsamlocalizer.config.CameraConfig;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.numbers.N8;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.stream.DoubleStream;

/**
 * One PhotonVision camera, as the localizer uses it: each frame's raw tag corners, and the camera's own multi-tag pose solve as a pose
 * candidate, which the localizer uses only to recover when it is lost.
 */
public class LocalizationCamera {
    private final int cameraID;
    private final PhotonCamera photonCamera;
    private final Transform3d robotToCamera;
    private final double timeOffsetSeconds;

    /**
     * @param cameraID          the camera's ID in the localizer's config
     * @param name              the camera's name in PhotonVision
     * @param robotToCamera     the camera's pose on the robot
     * @param timeOffsetSeconds how much later the camera's frames were really taken than their timestamps say
     */
    public LocalizationCamera(int cameraID, String name, Transform3d robotToCamera, double timeOffsetSeconds) {
        this.cameraID = cameraID;
        this.photonCamera = new PhotonCamera(name);
        this.robotToCamera = robotToCamera;
        this.timeOffsetSeconds = timeOffsetSeconds;
    }

    public int getCameraID() {
        return cameraID;
    }

    /**
     * @return whether PhotonVision has reported the camera's calibration
     */
    public boolean hasCalibration() {
        return photonCamera.getCameraMatrix().isPresent() && photonCamera.getDistCoeffs().isPresent();
    }

    /**
     * @return the camera's config, once PhotonVision has reported the camera's calibration
     */
    public Optional<CameraConfig> createConfig() {
        final Optional<Matrix<N3, N3>> cameraMatrix = photonCamera.getCameraMatrix();
        final Optional<Matrix<N8, N1>> distortionCoefficients = photonCamera.getDistCoeffs();
        if (cameraMatrix.isEmpty() || distortionCoefficients.isEmpty())
            return Optional.empty();

        final CameraConfig config = new CameraConfig();
        config.robotToCamera = robotToCamera;
        config.timeOffsetSeconds = timeOffsetSeconds;
        config.setIntrinsics(cameraMatrix.get().getData(), distortionCoefficients.get().getData());
        return Optional.of(config);
    }

    public PhotonCamera getPhotonCamera() {
        return photonCamera;
    }

    public Transform3d getRobotToCamera() {
        return robotToCamera;
    }

    /**
     * Adds every frame the camera produced since the previous call, with tags in it, to the batch. Call it once per loop, also before the
     * localizer starts, so old frames do not pile up.
     *
     * @param batch the loop's batch
     */
    public void addFrames(GTSAMCycleBatch batch) {
        for (PhotonPipelineResult result : photonCamera.getAllUnreadResults())
            addFrame(result, batch);
    }

    private void addFrame(PhotonPipelineResult result, GTSAMCycleBatch batch) {
        final List<TagObservation> tags = createTagObservations(result);
        if (tags.isEmpty())
            return;
        batch.addTagFrame(new TagFrame(cameraID, result.getTimestampSeconds(), tags));
        result.getMultiTagResult().ifPresentOrElse(
                multiTag -> addMultiTagCandidate(result, multiTag, batch),
                () -> result.getTargets().forEach(target -> addSingleTagCandidate(result, target, batch))
        );
    }

    private void addMultiTagCandidate(PhotonPipelineResult result, MultiTargetPNPResult multiTag, GTSAMCycleBatch batch) {
        final Pose3d fieldToCamera = new Pose3d().plus(multiTag.estimatedPose.best);
        batch.addPoseCandidate(createCandidate(result, fieldToCamera, 0, multiTag.fiducialIDsUsed.size()));
    }

    /**
     * Adds a single tag's pose solve, for a frame that has no multi-tag solve. The localizer trusts it only when its ambiguity is low and its
     * heading agrees with the gyro's, and gtsamcalibrator starts from one when only one tag hangs at home.
     */
    private void addSingleTagCandidate(PhotonPipelineResult result, PhotonTrackedTarget target, GTSAMCycleBatch batch) {
        // PhotonVision gives an ambiguity below zero when it has no solve.
        if (target.getPoseAmbiguity() < 0)
            return;
        LocalizationConstants.FIELD_LAYOUT.getTagPose(target.getFiducialId()).ifPresent(fieldToTag -> {
            final Pose3d fieldToCamera = fieldToTag.plus(target.getBestCameraToTarget().inverse());
            batch.addPoseCandidate(createCandidate(result, fieldToCamera, target.getPoseAmbiguity(), 1));
        });
    }

    private PoseCandidate createCandidate(PhotonPipelineResult result, Pose3d fieldToCamera, double ambiguity, int tagCount) {
        return new PoseCandidate(cameraID, result.getTimestampSeconds(), fieldToCamera.plus(robotToCamera.inverse()), ambiguity, tagCount);
    }

    private static List<TagObservation> createTagObservations(PhotonPipelineResult result) {
        final List<TagObservation> tags = new ArrayList<>();
        for (PhotonTrackedTarget target : result.getTargets())
            if (target.getFiducialId() >= 0 && target.getDetectedCorners().size() == 4)
                tags.add(new TagObservation(target.getFiducialId(), getCornersPixels(target)));
        return tags;
    }

    /**
     * @return the tag's 4 corners, {x0, y0, ..., x3, y3}, exactly as PhotonVision detected them
     */
    private static double[] getCornersPixels(PhotonTrackedTarget target) {
        return target.getDetectedCorners().stream().flatMapToDouble(corner -> DoubleStream.of(corner.x, corner.y)).toArray();
    }
}
