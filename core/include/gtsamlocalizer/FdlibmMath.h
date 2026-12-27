#pragma once

namespace gtsamlocalizer::fdlibm {
    /*
     * The two functions of FDLIBM that the swerve step builder needs, so that its results do not depend on the C library of the platform:
     * the same inputs give the same bits on every platform, and the bits Java gives, whose StrictMath is FDLIBM and whose Math.hypot and
     * Math.atan2 are StrictMath's. The platform's own hypot and atan2 may differ from these in the last bit.
     */

    /** @return sqrt(x * x + y * y), with an error below one unit in the last place, as FDLIBM's __ieee754_hypot calculates it */
    double hypot(double x, double y);

    /** @return the angle of the point (x, y), in -pi..pi, as FDLIBM's __ieee754_atan2 calculates it */
    double atan2(double y, double x);
}
