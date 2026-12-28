/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include <cstdint>

namespace gtsamlocalizer::simulator {
    /**
     * A seeded random number generator (PCG32 with Box-Muller normals).
     * The standard library's distributions differ between compilers, so this one is used to make a seed give the same run everywhere.
     */
    class Random {
    public:
        explicit Random(std::uint64_t seed);

        /**
         * @return a uniform number in [0, 1)
         */
        double uniform();

        double uniform(double minimum, double maximum);

        /**
         * @return a normal number with a mean of 0 and the given standard deviation
         */
        double normal(double standardDeviation);

        /**
         * @return true with the given probability
         */
        bool chance(double probability);

    private:
        std::uint32_t nextInteger();

        std::uint64_t state;
        std::uint64_t increment;
        bool hasSpareNormal = false;
        double spareNormal = 0;
    };
}
