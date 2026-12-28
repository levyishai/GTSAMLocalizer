/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/ChiSquare.h"

#include <algorithm>
#include <cmath>

namespace gtsamlocalizer {
    double ChiSquare::calculateQuantile(double probability, int degreesOfFreedom) {
        const double k = degreesOfFreedom;
        const double z = calculateStandardNormalQuantile(probability);
        const double term = 1 - 2 / (9 * k) + z * std::sqrt(2 / (9 * k));
        return k * std::max(term, 0.0) * std::max(term, 0.0) * std::max(term, 0.0);
    }

    double ChiSquare::calculateStandardNormalQuantile(double probability) {
        static const double A[] = {-3.969683028665376e+01, 2.209460984245205e+02, -2.759285104469687e+02,
                                   1.383577518672690e+02, -3.066479806614716e+01, 2.506628277459239e+00};
        static const double B[] = {-5.447609879822406e+01, 1.615858368580409e+02, -1.556989798598866e+02,
                                   6.680131188771972e+01, -1.328068155288572e+01};
        static const double C[] = {-7.784894002430293e-03, -3.223964580411365e-01, -2.400758277161838e+00,
                                   -2.549732539343734e+00, 4.374664141464968e+00, 2.938163982698783e+00};
        static const double D[] = {7.784695709041462e-03, 3.224671290700398e-01, 2.445134137142996e+00,
                                   3.754408661907416e+00};
        const double lowTail = 0.02425;

        if (probability < lowTail) {
            const double q = std::sqrt(-2 * std::log(probability));
            return (((((C[0] * q + C[1]) * q + C[2]) * q + C[3]) * q + C[4]) * q + C[5]) /
                   ((((D[0] * q + D[1]) * q + D[2]) * q + D[3]) * q + 1);
        }
        if (probability > 1 - lowTail) {
            const double q = std::sqrt(-2 * std::log(1 - probability));
            return -(((((C[0] * q + C[1]) * q + C[2]) * q + C[3]) * q + C[4]) * q + C[5]) /
                   ((((D[0] * q + D[1]) * q + D[2]) * q + D[3]) * q + 1);
        }

        const double q = probability - 0.5;
        const double r = q * q;
        return (((((A[0] * r + A[1]) * r + A[2]) * r + A[3]) * r + A[4]) * r + A[5]) * q /
               (((((B[0] * r + B[1]) * r + B[2]) * r + B[3]) * r + B[4]) * r + 1);
    }
}
