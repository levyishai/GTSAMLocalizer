#include "frcgtsamlocalizer/CameraModel.h"

namespace frcgtsamlocalizer {
    namespace {
        enum IntrinsicsIndex {
            FX = 0, FY, CX, CY, K1, K2, P1, P2, K3, K4, K5, K6
        };
    }

    CameraModel::Intrinsics CameraModel::createIntrinsics(const double cameraMatrix[9], const double distortionCoefficients[8]) {
        Intrinsics intrinsics;
        intrinsics << cameraMatrix[0], cameraMatrix[4], cameraMatrix[2], cameraMatrix[5],
                distortionCoefficients[0], distortionCoefficients[1], distortionCoefficients[2], distortionCoefficients[3],
                distortionCoefficients[4], distortionCoefficients[5], distortionCoefficients[6], distortionCoefficients[7];
        return intrinsics;
    }

    Eigen::Vector3d CameraModel::toOpticalFrame(const Eigen::Vector3d &pointInCameraFrame) {
        return getCameraToOpticalRotation() * pointInCameraFrame;
    }

    Eigen::Matrix3d CameraModel::getCameraToOpticalRotation() {
        Eigen::Matrix3d cameraToOptical;
        cameraToOptical << 0, -1, 0,
                0, 0, -1,
                1, 0, 0;
        return cameraToOptical;
    }

    CameraModel::CameraModel(const Intrinsics &intrinsics) : intrinsics(intrinsics) {
    }

    /**
     * The distortion of a normalized point (x, y), with r2 = x^2 + y^2:
     * radial = (1 + k1 r2 + k2 r2^2 + k3 r2^3) / (1 + k4 r2 + k5 r2^2 + k6 r2^3)
     * xd = x radial + 2 p1 x y + p2 (r2 + 2 x^2)
     * yd = y radial + p1 (r2 + 2 y^2) + 2 p2 x y
     * and the pixel is (fx xd + cx, fy yd + cy).
     * The derivatives below are taken by hand from these formulas, and the tests compare them with numerical derivatives.
     */
    Eigen::Vector2d CameraModel::project(const Eigen::Vector3d &pointInOpticalFrame,
                                         PointJacobian *jacobianWrtPoint,
                                         IntrinsicsJacobian *jacobianWrtIntrinsics) const {
        const double inverseDepth = 1.0 / pointInOpticalFrame.z();
        const double x = pointInOpticalFrame.x() * inverseDepth;
        const double y = pointInOpticalFrame.y() * inverseDepth;
        const double r2 = x * x + y * y;
        const double r4 = r2 * r2;
        const double r6 = r4 * r2;

        const double fx = intrinsics[FX], fy = intrinsics[FY];
        const double k1 = intrinsics[K1], k2 = intrinsics[K2], k3 = intrinsics[K3];
        const double k4 = intrinsics[K4], k5 = intrinsics[K5], k6 = intrinsics[K6];
        const double p1 = intrinsics[P1], p2 = intrinsics[P2];

        const double radialNumerator = 1 + k1 * r2 + k2 * r4 + k3 * r6;
        const double radialDenominator = 1 + k4 * r2 + k5 * r4 + k6 * r6;
        const double radial = radialNumerator / radialDenominator;
        const double distortedX = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
        const double distortedY = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;

        if (jacobianWrtPoint != nullptr) {
            const double radialNumeratorDerivative = k1 + 2 * k2 * r2 + 3 * k3 * r4;
            const double radialDenominatorDerivative = k4 + 2 * k5 * r2 + 3 * k6 * r4;
            const double radialDerivativeByR2 = (radialNumeratorDerivative * radialDenominator - radialNumerator * radialDenominatorDerivative) /
                                                (radialDenominator * radialDenominator);

            Eigen::Matrix2d distortedByNormalized;
            distortedByNormalized << radial + 2 * x * x * radialDerivativeByR2 + 2 * p1 * y + 6 * p2 * x,
                    2 * x * y * radialDerivativeByR2 + 2 * p1 * x + 2 * p2 * y,
                    2 * x * y * radialDerivativeByR2 + 2 * p1 * x + 2 * p2 * y,
                    radial + 2 * y * y * radialDerivativeByR2 + 6 * p1 * y + 2 * p2 * x;

            Eigen::Matrix<double, 2, 3> normalizedByPoint;
            normalizedByPoint << inverseDepth, 0, -x * inverseDepth,
                    0, inverseDepth, -y * inverseDepth;

            *jacobianWrtPoint = Eigen::Vector2d(fx, fy).asDiagonal() * distortedByNormalized * normalizedByPoint;
        }

        if (jacobianWrtIntrinsics != nullptr) {
            IntrinsicsJacobian &jacobian = *jacobianWrtIntrinsics;
            jacobian.setZero();
            jacobian(0, FX) = distortedX;
            jacobian(1, FY) = distortedY;
            jacobian(0, CX) = 1;
            jacobian(1, CY) = 1;

            const double inverseDenominator = 1.0 / radialDenominator;
            const double numeratorTermFactor = inverseDenominator;
            const double denominatorTermFactor = -radialNumerator * inverseDenominator * inverseDenominator;
            const double radialByCoefficient[6] = {
                    r2 * numeratorTermFactor, r4 * numeratorTermFactor, r6 * numeratorTermFactor,
                    r2 * denominatorTermFactor, r4 * denominatorTermFactor, r6 * denominatorTermFactor
            };
            const int radialCoefficientIndices[6] = {K1, K2, K3, K4, K5, K6};
            for (int i = 0; i < 6; i++) {
                jacobian(0, radialCoefficientIndices[i]) = fx * x * radialByCoefficient[i];
                jacobian(1, radialCoefficientIndices[i]) = fy * y * radialByCoefficient[i];
            }

            jacobian(0, P1) = fx * 2 * x * y;
            jacobian(0, P2) = fx * (r2 + 2 * x * x);
            jacobian(1, P1) = fy * (r2 + 2 * y * y);
            jacobian(1, P2) = fy * 2 * x * y;
        }

        return {fx * distortedX + intrinsics[CX], fy * distortedY + intrinsics[CY]};
    }

    /**
     * Steps out along the radius and stops at the first step where the distorted radius r * radial(r^2) no longer grows, or where the
     * rational model's denominator stops being positive. Only the radial terms are used, since the tangential ones are tiny.
     */
    double CameraModel::calculateMaximumNormalizedRadius(const Intrinsics &intrinsics) {
        constexpr double radiusStep = 1e-3;
        double previousDistortedRadius = 0;
        for (double radius = radiusStep; radius <= MAXIMUM_NORMALIZED_RADIUS; radius += radiusStep) {
            const double r2 = radius * radius;
            const double numerator = 1 + r2 * (intrinsics[K1] + r2 * (intrinsics[K2] + r2 * intrinsics[K3]));
            const double denominator = 1 + r2 * (intrinsics[K4] + r2 * (intrinsics[K5] + r2 * intrinsics[K6]));
            const double distortedRadius = radius * numerator / denominator;
            if (!(denominator > 0) || !(distortedRadius > previousDistortedRadius))
                return radius - radiusStep;
            previousDistortedRadius = distortedRadius;
        }
        return MAXIMUM_NORMALIZED_RADIUS;
    }

    bool CameraModel::canProject(const Eigen::Vector3d &pointInOpticalFrame, double maximumNormalizedRadius) {
        const double depth = pointInOpticalFrame.z();
        if (!(depth > MINIMUM_DEPTH_METERS))
            return false;
        const double maximumOffAxisDistance = maximumNormalizedRadius * depth;
        return pointInOpticalFrame.head<2>().squaredNorm() <= maximumOffAxisDistance * maximumOffAxisDistance;
    }

    const CameraModel::Intrinsics &CameraModel::getIntrinsics() const {
        return intrinsics;
    }
}
