#include "gtsamlocalizer/SwerveStepArrays.h"

namespace gtsamlocalizer::SwerveStepArrays {
    namespace {
        /** A rotation whose angle did not cross: only its cosine and sine are used. */
        PlanarRotation createRotation(double cosine, double sine) {
            return {0, cosine, sine};
        }

        double toNumber(bool flag) {
            return flag ? 1 : 0;
        }
    }

    size_t getSampleSize(size_t moduleCount) {
        return SAMPLE_HEADER_SIZE + MODULE_POSITION_SIZE * moduleCount;
    }

    bool decodeSamples(const double *values, size_t valueCount, size_t sampleCount, size_t moduleCount,
                       std::vector<SwerveOdometrySample> &samples) {
        if (valueCount / getSampleSize(moduleCount) < sampleCount)
            return false;
        samples.resize(sampleCount);
        for (SwerveOdometrySample &sample : samples) {
            sample.timeSeconds = values[0];
            sample.gyroYaw = createRotation(values[1], values[2]);
            sample.inverseGyroYaw = createRotation(values[3], values[4]);
            sample.pitchDegrees = values[5];
            sample.rollDegrees = values[6];
            sample.horizontalAccelerationG = values[7];
            values += SAMPLE_HEADER_SIZE;
            sample.modulePositions.resize(moduleCount);
            for (SwerveModulePosition &position : sample.modulePositions) {
                position.distanceMeters = values[0];
                position.steeringAngle = {values[1], values[2], values[3]};
                values += MODULE_POSITION_SIZE;
            }
        }
        return true;
    }

    void encodeFits(const SwerveOdometryStepBuilder &builder, const std::vector<SwerveStepFit> &fits, std::vector<double> &values) {
        values.clear();
        values.reserve(FITS_HEADER_SIZE + fits.size() * (FIT_HEADER_SIZE + MODULE_READING_SIZE * builder.getModuleCount()));
        values.insert(values.end(), {static_cast<double>(fits.size()), builder.getLatestKinematicResidualMeters(),
                                     builder.getLatestYawMismatchRadians(), toNumber(builder.wasCollisionDetected()),
                                     static_cast<double>(builder.getDroppedSampleCount()), static_cast<double>(builder.getGyroJumpCount())});
        for (const SwerveStepFit &fit : fits) {
            values.insert(values.end(), {fit.startTimeSeconds, fit.endTimeSeconds, fit.twist.xMeters, fit.twist.yMeters, fit.twist.yawRadians,
                                         fit.wheelYawChangeRadians, fit.kinematicResidualMeters, fit.yawMismatchRadians,
                                         toNumber(fit.isCollisionDetected), toNumber(fit.isGyroJump), fit.gyroYawChangeRadians});
            for (const SwerveModuleReading &reading : fit.moduleReadings)
                values.insert(values.end(), {reading.driveDistanceChangeMeters, reading.startSteeringAngleRadians,
                                             reading.endSteeringAngleRadians});
        }
    }
}
