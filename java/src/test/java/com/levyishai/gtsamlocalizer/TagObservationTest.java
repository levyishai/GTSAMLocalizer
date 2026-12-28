/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

class TagObservationTest {
    @Test
    void observationsAreEqualByTheirValues() {
        final double[] cornersPixels = {1, 2, 3, 4, 5, 6, 7, 8};
        final double[] otherCornersPixels = {1, 2, 3, 4, 5, 6, 7, 9};

        assertEquals(new TagObservation(8, cornersPixels), new TagObservation(8, cornersPixels.clone()));
        assertEquals(new TagObservation(8, cornersPixels).hashCode(), new TagObservation(8, cornersPixels.clone()).hashCode());
        assertNotEquals(new TagObservation(8, cornersPixels), new TagObservation(8, otherCornersPixels));
        assertNotEquals(new TagObservation(8, cornersPixels), new TagObservation(9, cornersPixels));
    }
}
