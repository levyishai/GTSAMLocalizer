#include "frcgtsamlocalizer/simulator/Random.h"

#include <cmath>

namespace frcgtsamlocalizer::simulator {
    Random::Random(std::uint64_t seed) : state(0), increment((seed << 1u) | 1u) {
        nextInteger();
        state += 0x853c49e6748fea9bULL ^ seed;
        nextInteger();
    }

    double Random::uniform() {
        return nextInteger() * (1.0 / 4294967296.0);
    }

    double Random::uniform(double minimum, double maximum) {
        return minimum + (maximum - minimum) * uniform();
    }

    double Random::normal(double standardDeviation) {
        if (hasSpareNormal) {
            hasSpareNormal = false;
            return spareNormal * standardDeviation;
        }

        const double radius = std::sqrt(-2 * std::log(1 - uniform()));
        const double angle = 2 * 3.14159265358979323846 * uniform();
        spareNormal = radius * std::sin(angle);
        hasSpareNormal = true;
        return radius * std::cos(angle) * standardDeviation;
    }

    bool Random::chance(double probability) {
        return uniform() < probability;
    }

    std::uint32_t Random::nextInteger() {
        const std::uint64_t oldState = state;
        state = oldState * 6364136223846793005ULL + increment;
        const auto xorShifted = static_cast<std::uint32_t>(((oldState >> 18u) ^ oldState) >> 27u);
        const auto rotation = static_cast<std::uint32_t>(oldState >> 59u);
        return (xorShifted >> rotation) | (xorShifted << ((32 - rotation) & 31u));
    }
}
