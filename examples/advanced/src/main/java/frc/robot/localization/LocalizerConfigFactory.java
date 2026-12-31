package frc.robot.localization;

import com.levyishai.gtsamlocalizer.config.CameraConfig;
import com.levyishai.gtsamlocalizer.config.EstimationMode;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.config.TagEstimationConfig;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * Makes the localizer's config from the constants and from the calibrations PhotonVision reports.
 */
class LocalizerConfigFactory {
    private LocalizerConfigFactory() {
    }

    /**
     * @param moduleLocations the swerve modules' locations on the robot
     * @return a config with every camera that has reported its calibration
     */
    static GTSAMLocalizerConfig createConfig(Translation2d[] moduleLocations) {
        final GTSAMLocalizerConfig config = GTSAMLocalizerConfig.createFromLayout(LocalizationConstants.FIELD_LAYOUT);
        config.odometryScale = LocalizationConstants.ODOMETRY_SCALE;
        // Not used by the localizer: a batch file carries them for gtsamcalibrator swerve.
        config.swerveModuleLocations = moduleLocations;
        if (LocalizationConstants.SHOULD_LEARN_FIELD)
            config.tagEstimation = TagEstimationConfig.createLearn();
        for (LocalizationCamera camera : LocalizationConstants.CAMERAS)
            camera.createConfig().ifPresent(cameraConfig -> config.cameras.put(camera.getCameraID(), cameraConfig));
        if (LocalizationConstants.SHOULD_LEARN_CAMERA_MOUNTS)
            config.cameras.values().forEach(LocalizerConfigFactory::learnMount);
        return config;
    }

    /**
     * Lets the localizer learn a camera's mount from the configured one, with a prior of 1 cm and 1 degree around it, and its time offset
     * with it, since a late camera otherwise looks like a turned one.
     */
    private static void learnMount(CameraConfig cameraConfig) {
        cameraConfig.mountMode = EstimationMode.ESTIMATED;
        cameraConfig.timeOffsetMode = EstimationMode.ESTIMATED;
    }
}
