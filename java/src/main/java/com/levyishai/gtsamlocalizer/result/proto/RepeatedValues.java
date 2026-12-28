/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.result.proto;

import us.hebi.quickbuf.RepeatedDouble;
import us.hebi.quickbuf.RepeatedInt;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Moves lists of numbers between the result's records and their protobuf messages.
 */
final class RepeatedValues {
    private RepeatedValues() {
    }

    /**
     * @param target the message's field, which gets the values after the ones it holds
     * @param values the values to add
     */
    static void addAll(RepeatedDouble target, List<Double> values) {
        target.reserve(values.size());
        for (double value : values)
            target.add(value);
    }

    /**
     * @param values a message's field
     * @return its values, as a list that cannot be changed
     */
    static List<Double> toList(RepeatedDouble values) {
        final List<Double> list = new ArrayList<>(values.length());
        for (int i = 0; i < values.length(); i++)
            list.add(values.get(i));
        return Collections.unmodifiableList(list);
    }

    /**
     * @param values a message's field
     * @return its values, as a list that cannot be changed
     */
    static List<Integer> toList(RepeatedInt values) {
        final List<Integer> list = new ArrayList<>(values.length());
        for (int i = 0; i < values.length(); i++)
            list.add(values.get(i));
        return Collections.unmodifiableList(list);
    }
}
