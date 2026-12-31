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
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

/**
 * One PhotonVision camera, as the localizer uses it: each frame's raw tag corners, and the camera's own multi-tag pose solve as a pose
 * candidate, which the localizer uses only to recover when it is lost.
 */
public class LocalizationCamera {
    private final int cameraID;
    private final PhotonCamera photonCamera;
    private final Transform3d robotToCamera;

    /**
     * @param cameraID      the camera's ID in the localizer's config
     * @param name          the camera's name in PhotonVision
     * @param robotToCamera the camera's pose on the robot
     */
    public LocalizationCamera(int cameraID, String name, Transform3d robotToCamera) {
        this.cameraID = cameraID;
        this.photonCamera = new PhotonCamera(name);
        this.robotToCamera = robotToCamera;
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
     * @return the camera's multi-tag pose solves among them, which the batch also has as pose candidates, with the single-tag ones
     */
    public List<PoseCandidate> addFrames(GTSAMCycleBatch batch) {
        final List<PoseCandidate> poseSolves = new ArrayList<>();
        for (PhotonPipelineResult result : photonCamera.getAllUnreadResults()) {
            final List<TagObservation> tags = createTagObservations(result);
            if (tags.isEmpty())
                continue;
            batch.addTagFrame(new TagFrame(cameraID, result.getTimestampSeconds(), tags));
            result.getMultiTagResult().ifPresent(multiTag -> {
                final Pose3d fieldToCamera = new Pose3d().plus(multiTag.estimatedPose.best);
                final Pose3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
                poseSolves.add(new PoseCandidate(cameraID, result.getTimestampSeconds(), fieldToRobot, 0, multiTag.fiducialIDsUsed.size()));
            });
            if (result.getMultiTagResult().isEmpty())
                addSingleTagCandidate(result, batch);
        }
        poseSolves.forEach(batch::addPoseCandidate);
        return poseSolves;
    }

    /**
     * Adds a single tag's pose solve, for a frame that has no multi-tag solve. The localizer trusts it only when its ambiguity is low and its
     * heading agrees with the gyro's, and gtsamcalibrator starts from one when only one tag hangs at home.
     */
    private void addSingleTagCandidate(PhotonPipelineResult result, GTSAMCycleBatch batch) {
        for (PhotonTrackedTarget target : result.getTargets()) {
            final Optional<Pose3d> fieldToTag = LocalizationConstants.FIELD_LAYOUT.getTagPose(target.getFiducialId());
            // PhotonVision gives an ambiguity below zero when it has no solve.
            if (fieldToTag.isEmpty() || target.getPoseAmbiguity() < 0)
                continue;
            final Pose3d fieldToRobot = fieldToTag.get().plus(target.getBestCameraToTarget().inverse()).plus(robotToCamera.inverse());
            batch.addPoseCandidate(new PoseCandidate(cameraID, result.getTimestampSeconds(), fieldToRobot, target.getPoseAmbiguity(), 1));
        }
    }

    /**
     * @return each tag's ID and its 4 corners {x0, y0, ..., x3, y3}, in pixels, exactly as PhotonVision detected them
     */
    private List<TagObservation> createTagObservations(PhotonPipelineResult result) {
        final List<TagObservation> tags = new ArrayList<>();
        for (PhotonTrackedTarget target : result.getTargets()) {
            final List<TargetCorner> corners = target.getDetectedCorners();
            if (target.getFiducialId() < 0 || corners.size() != 4)
                continue;
            final double[] cornersPixels = new double[8];
            for (int corner = 0; corner < 4; corner++) {
                cornersPixels[corner * 2] = corners.get(corner).x;
                cornersPixels[corner * 2 + 1] = corners.get(corner).y;
            }
            tags.add(new TagObservation(target.getFiducialId(), cornersPixels));
        }
        return tags;
    }
}
