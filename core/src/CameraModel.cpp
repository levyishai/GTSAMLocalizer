#include "gtsamlocalizer/CameraModel.h"

#if defined(__aarch64__) || defined(_M_ARM64)
#include <arm_neon.h>
#elif defined(__SSE2__) || defined(_M_X64) || defined(_M_AMD64)
#include <emmintrin.h>
#endif

namespace gtsamlocalizer {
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
        return {-pointInCameraFrame.y(), -pointInCameraFrame.z(), pointInCameraFrame.x()};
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
        const double inverseDenominator = 1.0 / radialDenominator;
        const double radial = radialNumerator * inverseDenominator;
        const double distortedX = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
        const double distortedY = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;

        if (jacobianWrtPoint != nullptr) {
            const double radialNumeratorDerivative = k1 + 2 * k2 * r2 + 3 * k3 * r4;
            const double radialDenominatorDerivative = k4 + 2 * k5 * r2 + 3 * k6 * r4;
            const double radialDerivativeByR2 = (radialNumeratorDerivative - radial * radialDenominatorDerivative) * inverseDenominator;

            const double dxd_dx = radial + 2 * x * x * radialDerivativeByR2 + 2 * p1 * y + 6 * p2 * x;
            const double dxd_dy = 2 * x * y * radialDerivativeByR2 + 2 * p1 * x + 2 * p2 * y;
            const double dyd_dy = radial + 2 * y * y * radialDerivativeByR2 + 6 * p1 * y + 2 * p2 * x;

            const double fxInvZ = fx * inverseDepth;
            const double fyInvZ = fy * inverseDepth;
            PointJacobian &j = *jacobianWrtPoint;
            j(0, 0) = fxInvZ * dxd_dx;
            j(0, 1) = fxInvZ * dxd_dy;
            j(0, 2) = -fxInvZ * (dxd_dx * x + dxd_dy * y);
            j(1, 0) = fyInvZ * dxd_dy;
            j(1, 1) = fyInvZ * dyd_dy;
            j(1, 2) = -fyInvZ * (dxd_dy * x + dyd_dy * y);
        }

        if (jacobianWrtIntrinsics != nullptr) {
            IntrinsicsJacobian &jacobian = *jacobianWrtIntrinsics;
            jacobian.setZero();
            jacobian(0, FX) = distortedX;
            jacobian(1, FY) = distortedY;
            jacobian(0, CX) = 1;
            jacobian(1, CY) = 1;

            const double numeratorTermFactor = inverseDenominator;
            const double denominatorTermFactor = -radial * inverseDenominator;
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

    void CameraModel::project2(const Eigen::Vector3d &point0, const Eigen::Vector3d &point1,
                               Eigen::Vector2d &pixel0, Eigen::Vector2d &pixel1,
                               PointJacobian *jacobianWrtPoint0,
                               PointJacobian *jacobianWrtPoint1,
                               IntrinsicsJacobian *jacobianWrtIntrinsics0,
                               IntrinsicsJacobian *jacobianWrtIntrinsics1) const {
#if defined(__aarch64__) || defined(_M_ARM64)
        const auto load2 = [](double a, double b) -> float64x2_t {
            const double arr[2] = {a, b};
            return vld1q_f64(arr);
        };

        const float64x2_t one = vdupq_n_f64(1.0);
        const float64x2_t two = vdupq_n_f64(2.0);
        const float64x2_t three = vdupq_n_f64(3.0);
        const float64x2_t six = vdupq_n_f64(6.0);

        const float64x2_t px = load2(point0.x(), point1.x());
        const float64x2_t py = load2(point0.y(), point1.y());
        const float64x2_t pz = load2(point0.z(), point1.z());

        const float64x2_t invZ = vdivq_f64(one, pz);
        const float64x2_t x = vmulq_f64(px, invZ);
        const float64x2_t y = vmulq_f64(py, invZ);
        const float64x2_t x2 = vmulq_f64(x, x);
        const float64x2_t y2 = vmulq_f64(y, y);
        const float64x2_t r2 = vaddq_f64(x2, y2);
        const float64x2_t r4 = vmulq_f64(r2, r2);
        const float64x2_t r6 = vmulq_f64(r4, r2);

        const float64x2_t fx = vdupq_n_f64(intrinsics[FX]);
        const float64x2_t fy = vdupq_n_f64(intrinsics[FY]);
        const float64x2_t cx = vdupq_n_f64(intrinsics[CX]);
        const float64x2_t cy = vdupq_n_f64(intrinsics[CY]);
        const float64x2_t k1 = vdupq_n_f64(intrinsics[K1]);
        const float64x2_t k2 = vdupq_n_f64(intrinsics[K2]);
        const float64x2_t k3 = vdupq_n_f64(intrinsics[K3]);
        const float64x2_t k4 = vdupq_n_f64(intrinsics[K4]);
        const float64x2_t k5 = vdupq_n_f64(intrinsics[K5]);
        const float64x2_t k6 = vdupq_n_f64(intrinsics[K6]);
        const float64x2_t p1 = vdupq_n_f64(intrinsics[P1]);
        const float64x2_t p2 = vdupq_n_f64(intrinsics[P2]);

        const float64x2_t radNum = vfmaq_f64(vfmaq_f64(vfmaq_f64(one, k1, r2), k2, r4), k3, r6);
        const float64x2_t radDen = vfmaq_f64(vfmaq_f64(vfmaq_f64(one, k4, r2), k5, r4), k6, r6);
        const float64x2_t invDen = vdivq_f64(one, radDen);
        const float64x2_t radial = vmulq_f64(radNum, invDen);

        const float64x2_t xy = vmulq_f64(x, y);
        const float64x2_t twoXY = vaddq_f64(xy, xy);
        const float64x2_t r2Plus2x2 = vaddq_f64(r2, vaddq_f64(x2, x2));
        const float64x2_t r2Plus2y2 = vaddq_f64(r2, vaddq_f64(y2, y2));

        const float64x2_t distX = vfmaq_f64(vfmaq_f64(vmulq_f64(x, radial), p1, twoXY), p2, r2Plus2x2);
        const float64x2_t distY = vfmaq_f64(vfmaq_f64(vmulq_f64(y, radial), p1, r2Plus2y2), p2, twoXY);

        const float64x2_t u = vfmaq_f64(cx, fx, distX);
        const float64x2_t v = vfmaq_f64(cy, fy, distY);
        pixel0 = Eigen::Vector2d(vgetq_lane_f64(u, 0), vgetq_lane_f64(v, 0));
        pixel1 = Eigen::Vector2d(vgetq_lane_f64(u, 1), vgetq_lane_f64(v, 1));

        if (jacobianWrtPoint0 != nullptr || jacobianWrtPoint1 != nullptr) {
            const float64x2_t radNumDeriv = vfmaq_f64(vfmaq_f64(k1, vmulq_f64(two, k2), r2), vmulq_f64(three, k3), r4);
            const float64x2_t radDenDeriv = vfmaq_f64(vfmaq_f64(k4, vmulq_f64(two, k5), r2), vmulq_f64(three, k6), r4);
            const float64x2_t radDerivByR2 = vmulq_f64(vfmsq_f64(radNumDeriv, radial, radDenDeriv), invDen);

            const float64x2_t twoP1 = vaddq_f64(p1, p1);
            const float64x2_t twoP2 = vaddq_f64(p2, p2);
            const float64x2_t sixP1 = vmulq_f64(six, p1);
            const float64x2_t sixP2 = vmulq_f64(six, p2);

            const float64x2_t dxd_dx = vfmaq_f64(vfmaq_f64(vfmaq_f64(radial, vaddq_f64(x2, x2), radDerivByR2), twoP1, y), sixP2, x);
            const float64x2_t dxd_dy = vfmaq_f64(vfmaq_f64(vmulq_f64(twoXY, radDerivByR2), twoP1, x), twoP2, y);
            const float64x2_t dyd_dy = vfmaq_f64(vfmaq_f64(vfmaq_f64(radial, vaddq_f64(y2, y2), radDerivByR2), sixP1, y), twoP2, x);

            const float64x2_t fxInvZ = vmulq_f64(fx, invZ);
            const float64x2_t fyInvZ = vmulq_f64(fy, invZ);

            const float64x2_t j00 = vmulq_f64(fxInvZ, dxd_dx);
            const float64x2_t j01 = vmulq_f64(fxInvZ, dxd_dy);
            const float64x2_t j02 = vnegq_f64(vmulq_f64(fxInvZ, vfmaq_f64(vmulq_f64(dxd_dx, x), dxd_dy, y)));
            const float64x2_t j10 = vmulq_f64(fyInvZ, dxd_dy);
            const float64x2_t j11 = vmulq_f64(fyInvZ, dyd_dy);
            const float64x2_t j12 = vnegq_f64(vmulq_f64(fyInvZ, vfmaq_f64(vmulq_f64(dxd_dy, x), dyd_dy, y)));

            if (jacobianWrtPoint0 != nullptr) {
                PointJacobian &j = *jacobianWrtPoint0;
                j(0, 0) = vgetq_lane_f64(j00, 0);
                j(0, 1) = vgetq_lane_f64(j01, 0);
                j(0, 2) = vgetq_lane_f64(j02, 0);
                j(1, 0) = vgetq_lane_f64(j10, 0);
                j(1, 1) = vgetq_lane_f64(j11, 0);
                j(1, 2) = vgetq_lane_f64(j12, 0);
            }
            if (jacobianWrtPoint1 != nullptr) {
                PointJacobian &j = *jacobianWrtPoint1;
                j(0, 0) = vgetq_lane_f64(j00, 1);
                j(0, 1) = vgetq_lane_f64(j01, 1);
                j(0, 2) = vgetq_lane_f64(j02, 1);
                j(1, 0) = vgetq_lane_f64(j10, 1);
                j(1, 1) = vgetq_lane_f64(j11, 1);
                j(1, 2) = vgetq_lane_f64(j12, 1);
            }
        }

        if (jacobianWrtIntrinsics0 != nullptr || jacobianWrtIntrinsics1 != nullptr) {
            const float64x2_t negRadInvDen = vnegq_f64(vmulq_f64(radial, invDen));
            const float64x2_t fxX = vmulq_f64(fx, x);
            const float64x2_t fyY = vmulq_f64(fy, y);
            const float64x2_t fxXInvDen = vmulq_f64(fxX, invDen);
            const float64x2_t fyYInvDen = vmulq_f64(fyY, invDen);
            const float64x2_t fxXNegRadInvDen = vmulq_f64(fxX, negRadInvDen);
            const float64x2_t fyYNegRadInvDen = vmulq_f64(fyY, negRadInvDen);

            const float64x2_t jk1_0 = vmulq_f64(fxXInvDen, r2);
            const float64x2_t jk2_0 = vmulq_f64(fxXInvDen, r4);
            const float64x2_t jk3_0 = vmulq_f64(fxXInvDen, r6);
            const float64x2_t jk4_0 = vmulq_f64(fxXNegRadInvDen, r2);
            const float64x2_t jk5_0 = vmulq_f64(fxXNegRadInvDen, r4);
            const float64x2_t jk6_0 = vmulq_f64(fxXNegRadInvDen, r6);

            const float64x2_t jk1_1 = vmulq_f64(fyYInvDen, r2);
            const float64x2_t jk2_1 = vmulq_f64(fyYInvDen, r4);
            const float64x2_t jk3_1 = vmulq_f64(fyYInvDen, r6);
            const float64x2_t jk4_1 = vmulq_f64(fyYNegRadInvDen, r2);
            const float64x2_t jk5_1 = vmulq_f64(fyYNegRadInvDen, r4);
            const float64x2_t jk6_1 = vmulq_f64(fyYNegRadInvDen, r6);

            const float64x2_t jp1_0 = vmulq_f64(fx, twoXY);
            const float64x2_t jp2_0 = vmulq_f64(fx, r2Plus2x2);
            const float64x2_t jp1_1 = vmulq_f64(fy, r2Plus2y2);
            const float64x2_t jp2_1 = vmulq_f64(fy, twoXY);

            auto writeIntr = [&](IntrinsicsJacobian *out, int lane) {
                if (out == nullptr) return;
                IntrinsicsJacobian &j = *out;
                j.setZero();
                const auto laneVal = [&](float64x2_t vec) -> double {
                    return lane == 0 ? vgetq_lane_f64(vec, 0) : vgetq_lane_f64(vec, 1);
                };
                j(0, FX) = laneVal(distX);
                j(1, FY) = laneVal(distY);
                j(0, CX) = 1.0;
                j(1, CY) = 1.0;
                j(0, K1) = laneVal(jk1_0);
                j(0, K2) = laneVal(jk2_0);
                j(0, K3) = laneVal(jk3_0);
                j(0, K4) = laneVal(jk4_0);
                j(0, K5) = laneVal(jk5_0);
                j(0, K6) = laneVal(jk6_0);
                j(1, K1) = laneVal(jk1_1);
                j(1, K2) = laneVal(jk2_1);
                j(1, K3) = laneVal(jk3_1);
                j(1, K4) = laneVal(jk4_1);
                j(1, K5) = laneVal(jk5_1);
                j(1, K6) = laneVal(jk6_1);
                j(0, P1) = laneVal(jp1_0);
                j(0, P2) = laneVal(jp2_0);
                j(1, P1) = laneVal(jp1_1);
                j(1, P2) = laneVal(jp2_1);
            };
            writeIntr(jacobianWrtIntrinsics0, 0);
            writeIntr(jacobianWrtIntrinsics1, 1);
        }
#elif defined(__SSE2__) || defined(_M_X64) || defined(_M_AMD64)
        // Baseline x86_64 SSE2 (no FMA): follows the exact scalar parenthesization and
        // evaluation order of project(), producing bit-for-bit identical IEEE-754 results
        // including NaN/Inf propagation.
        const auto lane0 = [](__m128d v) -> double { return _mm_cvtsd_f64(v); };
        const auto lane1 = [](__m128d v) -> double { return _mm_cvtsd_f64(_mm_unpackhi_pd(v, v)); };

        const __m128d one = _mm_set1_pd(1.0);
        const __m128d two = _mm_set1_pd(2.0);
        const __m128d three = _mm_set1_pd(3.0);
        const __m128d six = _mm_set1_pd(6.0);
        const __m128d signMask = _mm_set1_pd(-0.0);

        const __m128d px = _mm_set_pd(point1.x(), point0.x());
        const __m128d py = _mm_set_pd(point1.y(), point0.y());
        const __m128d pz = _mm_set_pd(point1.z(), point0.z());

        const __m128d invZ = _mm_div_pd(one, pz);
        const __m128d x = _mm_mul_pd(px, invZ);
        const __m128d y = _mm_mul_pd(py, invZ);
        const __m128d r2 = _mm_add_pd(_mm_mul_pd(x, x), _mm_mul_pd(y, y));
        const __m128d r4 = _mm_mul_pd(r2, r2);
        const __m128d r6 = _mm_mul_pd(r4, r2);

        const __m128d fx = _mm_set1_pd(intrinsics[FX]);
        const __m128d fy = _mm_set1_pd(intrinsics[FY]);
        const __m128d cx = _mm_set1_pd(intrinsics[CX]);
        const __m128d cy = _mm_set1_pd(intrinsics[CY]);
        const __m128d k1 = _mm_set1_pd(intrinsics[K1]);
        const __m128d k2 = _mm_set1_pd(intrinsics[K2]);
        const __m128d k3 = _mm_set1_pd(intrinsics[K3]);
        const __m128d k4 = _mm_set1_pd(intrinsics[K4]);
        const __m128d k5 = _mm_set1_pd(intrinsics[K5]);
        const __m128d k6 = _mm_set1_pd(intrinsics[K6]);
        const __m128d p1 = _mm_set1_pd(intrinsics[P1]);
        const __m128d p2 = _mm_set1_pd(intrinsics[P2]);

        const __m128d radNum = _mm_add_pd(_mm_add_pd(_mm_add_pd(one, _mm_mul_pd(k1, r2)), _mm_mul_pd(k2, r4)), _mm_mul_pd(k3, r6));
        const __m128d radDen = _mm_add_pd(_mm_add_pd(_mm_add_pd(one, _mm_mul_pd(k4, r2)), _mm_mul_pd(k5, r4)), _mm_mul_pd(k6, r6));
        const __m128d invDen = _mm_div_pd(one, radDen);
        const __m128d radial = _mm_mul_pd(radNum, invDen);

        const __m128d twoX = _mm_mul_pd(two, x);
        const __m128d twoY = _mm_mul_pd(two, y);
        const __m128d twoX2 = _mm_mul_pd(twoX, x);
        const __m128d twoY2 = _mm_mul_pd(twoY, y);
        const __m128d r2Plus2x2 = _mm_add_pd(r2, twoX2);
        const __m128d r2Plus2y2 = _mm_add_pd(r2, twoY2);
        const __m128d twoP1 = _mm_mul_pd(two, p1);
        const __m128d twoP2 = _mm_mul_pd(two, p2);

        const __m128d distX = _mm_add_pd(
                _mm_add_pd(_mm_mul_pd(x, radial), _mm_mul_pd(_mm_mul_pd(twoP1, x), y)),
                _mm_mul_pd(p2, r2Plus2x2));
        const __m128d distY = _mm_add_pd(
                _mm_add_pd(_mm_mul_pd(y, radial), _mm_mul_pd(p1, r2Plus2y2)),
                _mm_mul_pd(_mm_mul_pd(twoP2, x), y));

        const __m128d u = _mm_add_pd(_mm_mul_pd(fx, distX), cx);
        const __m128d v = _mm_add_pd(_mm_mul_pd(fy, distY), cy);
        pixel0 = Eigen::Vector2d(lane0(u), lane0(v));
        pixel1 = Eigen::Vector2d(lane1(u), lane1(v));

        if (jacobianWrtPoint0 != nullptr || jacobianWrtPoint1 != nullptr) {
            const __m128d radNumDeriv = _mm_add_pd(
                    _mm_add_pd(k1, _mm_mul_pd(_mm_mul_pd(two, k2), r2)),
                    _mm_mul_pd(_mm_mul_pd(three, k3), r4));
            const __m128d radDenDeriv = _mm_add_pd(
                    _mm_add_pd(k4, _mm_mul_pd(_mm_mul_pd(two, k5), r2)),
                    _mm_mul_pd(_mm_mul_pd(three, k6), r4));
            const __m128d radDerivByR2 = _mm_mul_pd(_mm_sub_pd(radNumDeriv, _mm_mul_pd(radial, radDenDeriv)), invDen);

            const __m128d sixP1 = _mm_mul_pd(six, p1);
            const __m128d sixP2 = _mm_mul_pd(six, p2);

            const __m128d dxd_dx = _mm_add_pd(
                    _mm_add_pd(_mm_add_pd(radial, _mm_mul_pd(twoX2, radDerivByR2)), _mm_mul_pd(twoP1, y)),
                    _mm_mul_pd(sixP2, x));
            const __m128d dxd_dy = _mm_add_pd(
                    _mm_add_pd(_mm_mul_pd(_mm_mul_pd(twoX, y), radDerivByR2), _mm_mul_pd(twoP1, x)),
                    _mm_mul_pd(twoP2, y));
            const __m128d dyd_dy = _mm_add_pd(
                    _mm_add_pd(_mm_add_pd(radial, _mm_mul_pd(twoY2, radDerivByR2)), _mm_mul_pd(sixP1, y)),
                    _mm_mul_pd(twoP2, x));

            const __m128d fxInvZ = _mm_mul_pd(fx, invZ);
            const __m128d fyInvZ = _mm_mul_pd(fy, invZ);
            const __m128d negFxInvZ = _mm_xor_pd(fxInvZ, signMask);
            const __m128d negFyInvZ = _mm_xor_pd(fyInvZ, signMask);

            const __m128d j00 = _mm_mul_pd(fxInvZ, dxd_dx);
            const __m128d j01 = _mm_mul_pd(fxInvZ, dxd_dy);
            const __m128d j02 = _mm_mul_pd(negFxInvZ, _mm_add_pd(_mm_mul_pd(dxd_dx, x), _mm_mul_pd(dxd_dy, y)));
            const __m128d j10 = _mm_mul_pd(fyInvZ, dxd_dy);
            const __m128d j11 = _mm_mul_pd(fyInvZ, dyd_dy);
            const __m128d j12 = _mm_mul_pd(negFyInvZ, _mm_add_pd(_mm_mul_pd(dxd_dy, x), _mm_mul_pd(dyd_dy, y)));

            if (jacobianWrtPoint0 != nullptr) {
                PointJacobian &j = *jacobianWrtPoint0;
                j(0, 0) = lane0(j00);
                j(0, 1) = lane0(j01);
                j(0, 2) = lane0(j02);
                j(1, 0) = lane0(j10);
                j(1, 1) = lane0(j11);
                j(1, 2) = lane0(j12);
            }
            if (jacobianWrtPoint1 != nullptr) {
                PointJacobian &j = *jacobianWrtPoint1;
                j(0, 0) = lane1(j00);
                j(0, 1) = lane1(j01);
                j(0, 2) = lane1(j02);
                j(1, 0) = lane1(j10);
                j(1, 1) = lane1(j11);
                j(1, 2) = lane1(j12);
            }
        }

        if (jacobianWrtIntrinsics0 != nullptr || jacobianWrtIntrinsics1 != nullptr) {
            const __m128d denomTermFactor = _mm_mul_pd(_mm_xor_pd(radial, signMask), invDen);
            const __m128d radByK1 = _mm_mul_pd(r2, invDen);
            const __m128d radByK2 = _mm_mul_pd(r4, invDen);
            const __m128d radByK3 = _mm_mul_pd(r6, invDen);
            const __m128d radByK4 = _mm_mul_pd(r2, denomTermFactor);
            const __m128d radByK5 = _mm_mul_pd(r4, denomTermFactor);
            const __m128d radByK6 = _mm_mul_pd(r6, denomTermFactor);

            const __m128d fxX = _mm_mul_pd(fx, x);
            const __m128d fyY = _mm_mul_pd(fy, y);

            const __m128d jk1_0 = _mm_mul_pd(fxX, radByK1);
            const __m128d jk2_0 = _mm_mul_pd(fxX, radByK2);
            const __m128d jk3_0 = _mm_mul_pd(fxX, radByK3);
            const __m128d jk4_0 = _mm_mul_pd(fxX, radByK4);
            const __m128d jk5_0 = _mm_mul_pd(fxX, radByK5);
            const __m128d jk6_0 = _mm_mul_pd(fxX, radByK6);

            const __m128d jk1_1 = _mm_mul_pd(fyY, radByK1);
            const __m128d jk2_1 = _mm_mul_pd(fyY, radByK2);
            const __m128d jk3_1 = _mm_mul_pd(fyY, radByK3);
            const __m128d jk4_1 = _mm_mul_pd(fyY, radByK4);
            const __m128d jk5_1 = _mm_mul_pd(fyY, radByK5);
            const __m128d jk6_1 = _mm_mul_pd(fyY, radByK6);

            const __m128d jp1_0 = _mm_mul_pd(_mm_mul_pd(_mm_mul_pd(fx, two), x), y);
            const __m128d jp2_0 = _mm_mul_pd(fx, r2Plus2x2);
            const __m128d jp1_1 = _mm_mul_pd(fy, r2Plus2y2);
            const __m128d jp2_1 = _mm_mul_pd(_mm_mul_pd(_mm_mul_pd(fy, two), x), y);

            auto writeIntr = [&](IntrinsicsJacobian *out, int lane) {
                if (out == nullptr) return;
                IntrinsicsJacobian &j = *out;
                j.setZero();
                const auto laneVal = [&](__m128d vec) -> double {
                    return lane == 0 ? lane0(vec) : lane1(vec);
                };
                j(0, FX) = laneVal(distX);
                j(1, FY) = laneVal(distY);
                j(0, CX) = 1.0;
                j(1, CY) = 1.0;
                j(0, K1) = laneVal(jk1_0);
                j(0, K2) = laneVal(jk2_0);
                j(0, K3) = laneVal(jk3_0);
                j(0, K4) = laneVal(jk4_0);
                j(0, K5) = laneVal(jk5_0);
                j(0, K6) = laneVal(jk6_0);
                j(1, K1) = laneVal(jk1_1);
                j(1, K2) = laneVal(jk2_1);
                j(1, K3) = laneVal(jk3_1);
                j(1, K4) = laneVal(jk4_1);
                j(1, K5) = laneVal(jk5_1);
                j(1, K6) = laneVal(jk6_1);
                j(0, P1) = laneVal(jp1_0);
                j(0, P2) = laneVal(jp2_0);
                j(1, P1) = laneVal(jp1_1);
                j(1, P2) = laneVal(jp2_1);
            };
            writeIntr(jacobianWrtIntrinsics0, 0);
            writeIntr(jacobianWrtIntrinsics1, 1);
        }
#else
        pixel0 = project(point0, jacobianWrtPoint0, jacobianWrtIntrinsics0);
        pixel1 = project(point1, jacobianWrtPoint1, jacobianWrtIntrinsics1);
#endif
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
