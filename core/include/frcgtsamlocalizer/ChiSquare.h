#pragma once

namespace frcgtsamlocalizer {
    /**
     * The chi-square quantile, which is the frame gate's threshold.
     */
    class ChiSquare {
    public:
        /**
         * Approximates the chi-square quantile with the Wilson-Hilferty transformation, which is accurate to a few percent
         * for the degrees of freedom a frame has (8 per tag) and needs no statistics library.
         *
         * @param probability      the probability, between 0 and 1, exclusive
         * @param degreesOfFreedom the degrees of freedom, at least 1
         * @return the value below which a chi-square variable falls with the given probability
         */
        static double calculateQuantile(double probability, int degreesOfFreedom);

        /**
         * @param probability the probability, between 0 and 1, exclusive
         * @return the standard normal quantile, from Acklam's rational approximation (relative error below 1.2e-9)
         */
        static double calculateStandardNormalQuantile(double probability);
    };
}
