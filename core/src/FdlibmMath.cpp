/*
 * hypot, atan2 and atan below are FDLIBM's e_hypot.c, e_atan2.c and s_atan.c, with the words of a double read and written through
 * memcpy instead of FDLIBM's __HI and __LO macros. Every operation and its order are FDLIBM's. FDLIBM's notice:
 *
 * ====================================================
 * Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
 *
 * Developed at SunSoft, a Sun Microsystems, Inc. business.
 * Permission to use, copy, modify, and distribute this
 * software is freely granted, provided that this notice
 * is preserved.
 * ====================================================
 */
#include "gtsamlocalizer/FdlibmMath.h"

#include <cmath>
#include <cstdint>
#include <cstring>

namespace gtsamlocalizer::fdlibm {
    namespace {
        /** @return the sign, the exponent and the top 20 bits of the fraction */
        int32_t getHighWord(double value) {
            uint64_t bits;
            std::memcpy(&bits, &value, sizeof(bits));
            return static_cast<int32_t>(bits >> 32);
        }

        /** @return the low 32 bits of the fraction */
        uint32_t getLowWord(double value) {
            uint64_t bits;
            std::memcpy(&bits, &value, sizeof(bits));
            return static_cast<uint32_t>(bits);
        }

        void setHighWord(double &value, int32_t highWord) {
            uint64_t bits;
            std::memcpy(&bits, &value, sizeof(bits));
            bits = (static_cast<uint64_t>(static_cast<uint32_t>(highWord)) << 32) | (bits & 0xffffffffULL);
            std::memcpy(&value, &bits, sizeof(bits));
        }

        const double ATAN_HIGH[] = {
                4.63647609000806093515e-01, /* atan(0.5)hi 0x3FDDAC67, 0x0561BB4F */
                7.85398163397448278999e-01, /* atan(1.0)hi 0x3FE921FB, 0x54442D18 */
                9.82793723247329054082e-01, /* atan(1.5)hi 0x3FEF730B, 0xD281F69B */
                1.57079632679489655800e+00, /* atan(inf)hi 0x3FF921FB, 0x54442D18 */
        };

        const double ATAN_LOW[] = {
                2.26987774529616870924e-17, /* atan(0.5)lo 0x3C7A2B7F, 0x222F65E2 */
                3.06161699786838301793e-17, /* atan(1.0)lo 0x3C81A626, 0x33145C07 */
                1.39033110312309984516e-17, /* atan(1.5)lo 0x3C700788, 0x7AF0CBBD */
                6.12323399573676603587e-17, /* atan(inf)lo 0x3C91A626, 0x33145C07 */
        };

        const double ATAN_COEFFICIENTS[] = {
                3.33333333333329318027e-01, /* 0x3FD55555, 0x5555550D */
                -1.99999999998764832476e-01, /* 0xBFC99999, 0x9998EBC4 */
                1.42857142725034663711e-01, /* 0x3FC24924, 0x920083FF */
                -1.11111104054623557880e-01, /* 0xBFBC71C6, 0xFE231671 */
                9.09088713343650656196e-02, /* 0x3FB745CD, 0xC54C206E */
                -7.69187620504482999495e-02, /* 0xBFB3B0F2, 0xAF749A6D */
                6.66107313738753120669e-02, /* 0x3FB10D66, 0xA0D03D51 */
                -5.83357013379057348645e-02, /* 0xBFADDE2D, 0x52DEFD9A */
                4.97687799461593236017e-02, /* 0x3FA97B4B, 0x24760DEB */
                -3.65315727442169155270e-02, /* 0xBFA2B444, 0x2C6A6C2F */
                1.62858201153657823623e-02, /* 0x3F90AD3A, 0xE322DA11 */
        };

        const double ONE = 1.0;
        const double HUGE_VALUE = 1.0e300;
        const double TINY = 1.0e-300;
        const double ZERO = 0.0;
        const double PI_OVER_4 = 7.8539816339744827900E-01; /* 0x3FE921FB, 0x54442D18 */
        const double PI_OVER_2 = 1.5707963267948965580E+00; /* 0x3FF921FB, 0x54442D18 */
        const double PI = 3.1415926535897931160E+00; /* 0x400921FB, 0x54442D18 */
        const double PI_LOW = 1.2246467991473531772E-16; /* 0x3CA1A626, 0x33145C07 */

        /** FDLIBM's atan (s_atan.c). */
        double atan(double x) {
            const double *aT = ATAN_COEFFICIENTS;
            double w, s1, s2, z;
            int32_t ix, hx, id;

            hx = getHighWord(x);
            ix = hx & 0x7fffffff;
            if (ix >= 0x44100000) { /* if |x| >= 2^66 */
                if (ix > 0x7ff00000 || (ix == 0x7ff00000 && (getLowWord(x) != 0)))
                    return x + x; /* NaN */
                if (hx > 0)
                    return ATAN_HIGH[3] + ATAN_LOW[3];
                else
                    return -ATAN_HIGH[3] - ATAN_LOW[3];
            }
            if (ix < 0x3fdc0000) { /* |x| < 0.4375 */
                if (ix < 0x3e200000) { /* |x| < 2^-29 */
                    if (HUGE_VALUE + x > ONE)
                        return x; /* raise inexact */
                }
                id = -1;
            } else {
                x = std::fabs(x);
                if (ix < 0x3ff30000) { /* |x| < 1.1875 */
                    if (ix < 0x3fe60000) { /* 7/16 <=|x|<11/16 */
                        id = 0;
                        x = (2.0 * x - ONE) / (2.0 + x);
                    } else { /* 11/16<=|x|< 19/16 */
                        id = 1;
                        x = (x - ONE) / (x + ONE);
                    }
                } else {
                    if (ix < 0x40038000) { /* |x| < 2.4375 */
                        id = 2;
                        x = (x - 1.5) / (ONE + 1.5 * x);
                    } else { /* 2.4375 <= |x| < 2^66 */
                        id = 3;
                        x = -1.0 / x;
                    }
                }
            }
            /* end of argument reduction */
            z = x * x;
            w = z * z;
            /* break sum from i=0 to 10 aT[i]z**(i+1) into odd and even poly */
            s1 = z * (aT[0] + w * (aT[2] + w * (aT[4] + w * (aT[6] + w * (aT[8] + w * aT[10])))));
            s2 = w * (aT[1] + w * (aT[3] + w * (aT[5] + w * (aT[7] + w * aT[9]))));
            if (id < 0)
                return x - x * (s1 + s2);
            z = ATAN_HIGH[id] - ((x * (s1 + s2) - ATAN_LOW[id]) - x);
            return (hx < 0) ? -z : z;
        }
    }

    /* FDLIBM's __ieee754_hypot (e_hypot.c). */
    double hypot(double x, double y) {
        double a = x, b = y, t1, t2, y1, y2, w;
        int32_t j, k, ha, hb;

        ha = getHighWord(x) & 0x7fffffff; /* high word of  x */
        hb = getHighWord(y) & 0x7fffffff; /* high word of  y */
        if (hb > ha) {
            a = y;
            b = x;
            j = ha;
            ha = hb;
            hb = j;
        } else {
            a = x;
            b = y;
        }
        setHighWord(a, ha); /* a <- |a| */
        setHighWord(b, hb); /* b <- |b| */
        if ((ha - hb) > 0x3c00000)
            return a + b; /* x/y > 2**60 */
        k = 0;
        if (ha > 0x5f300000) { /* a>2**500 */
            if (ha >= 0x7ff00000) { /* Inf or NaN */
                w = a + b; /* for sNaN */
                if (((ha & 0xfffff) | getLowWord(a)) == 0)
                    w = a;
                if (((hb ^ 0x7ff00000) | getLowWord(b)) == 0)
                    w = b;
                return w;
            }
            /* scale a and b by 2**-600 */
            ha -= 0x25800000;
            hb -= 0x25800000;
            k += 600;
            setHighWord(a, ha);
            setHighWord(b, hb);
        }
        if (hb < 0x20b00000) { /* b < 2**-500 */
            if (hb <= 0x000fffff) { /* subnormal b or 0 */
                if ((static_cast<uint32_t>(hb) | getLowWord(b)) == 0)
                    return a;
                t1 = 0;
                setHighWord(t1, 0x7fd00000); /* t1=2^1022 */
                b *= t1;
                a *= t1;
                k -= 1022;
            } else { /* scale a and b by 2^600 */
                ha += 0x25800000; /* a *= 2^600 */
                hb += 0x25800000; /* b *= 2^600 */
                k -= 600;
                setHighWord(a, ha);
                setHighWord(b, hb);
            }
        }
        /* medium size a and b */
        w = a - b;
        if (w > b) {
            t1 = 0;
            setHighWord(t1, ha);
            t2 = a - t1;
            w = std::sqrt(t1 * t1 - (b * (-b) - t2 * (a + t1)));
        } else {
            a = a + a;
            y1 = 0;
            setHighWord(y1, hb);
            y2 = b - y1;
            t1 = 0;
            setHighWord(t1, ha + 0x00100000);
            t2 = a - t1;
            w = std::sqrt(t1 * y1 - (w * (-w) - (t1 * y2 + t2 * b)));
        }
        if (k != 0) {
            t1 = 1.0;
            setHighWord(t1, getHighWord(t1) + k * 0x100000);
            return t1 * w;
        }
        return w;
    }

    /* FDLIBM's __ieee754_atan2 (e_atan2.c). */
    double atan2(double y, double x) {
        double z;
        int32_t k, m, hx, hy, ix, iy;
        uint32_t lx, ly;

        hx = getHighWord(x);
        ix = hx & 0x7fffffff;
        lx = getLowWord(x);
        hy = getHighWord(y);
        iy = hy & 0x7fffffff;
        ly = getLowWord(y);
        if ((static_cast<uint32_t>(ix) | ((lx | (0u - lx)) >> 31)) > 0x7ff00000u ||
            (static_cast<uint32_t>(iy) | ((ly | (0u - ly)) >> 31)) > 0x7ff00000u) /* x or y is NaN */
            return x + y;
        if (((static_cast<uint32_t>(hx) - 0x3ff00000u) | lx) == 0)
            return atan(y); /* x=1.0 */
        m = ((hy >> 31) & 1) | ((hx >> 30) & 2); /* 2*sign(x)+sign(y) */

        /* when y = 0 */
        if ((static_cast<uint32_t>(iy) | ly) == 0) {
            switch (m) {
                case 0:
                case 1:
                    return y; /* atan(+-0,+anything)=+-0 */
                case 2:
                    return PI + TINY; /* atan(+0,-anything) = pi */
                default:
                    return -PI - TINY; /* atan(-0,-anything) =-pi */
            }
        }
        /* when x = 0 */
        if ((static_cast<uint32_t>(ix) | lx) == 0)
            return (hy < 0) ? -PI_OVER_2 - TINY : PI_OVER_2 + TINY;

        /* when x is INF */
        if (ix == 0x7ff00000) {
            if (iy == 0x7ff00000) {
                switch (m) {
                    case 0:
                        return PI_OVER_4 + TINY; /* atan(+INF,+INF) */
                    case 1:
                        return -PI_OVER_4 - TINY; /* atan(-INF,+INF) */
                    case 2:
                        return 3.0 * PI_OVER_4 + TINY; /*atan(+INF,-INF)*/
                    default:
                        return -3.0 * PI_OVER_4 - TINY; /*atan(-INF,-INF)*/
                }
            } else {
                switch (m) {
                    case 0:
                        return ZERO; /* atan(+...,+INF) */
                    case 1:
                        return -ZERO; /* atan(-...,+INF) */
                    case 2:
                        return PI + TINY; /* atan(+...,-INF) */
                    default:
                        return -PI - TINY; /* atan(-...,-INF) */
                }
            }
        }
        /* when y is INF */
        if (iy == 0x7ff00000)
            return (hy < 0) ? -PI_OVER_2 - TINY : PI_OVER_2 + TINY;

        /* compute y/x */
        k = (iy - ix) >> 20;
        if (k > 60)
            z = PI_OVER_2 + 0.5 * PI_LOW; /* |y/x| >  2**60 */
        else if (hx < 0 && k < -60)
            z = 0.0; /* |y|/x < -2**60 */
        else
            z = atan(std::fabs(y / x)); /* safe to do y/x */
        switch (m) {
            case 0:
                return z; /* atan(+,+) */
            case 1:
                z = -z;
                return z; /* atan(-,+) */
            case 2:
                return PI - (z - PI_LOW); /* atan(+,-) */
            default: /* case 3 */
                return (z - PI_LOW) - PI; /* atan(-,-) */
        }
    }
}
