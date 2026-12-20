package com.levyishai.frcgtsamlocalizer.config;

/**
 * What pins the whole tag map when tags are estimated. The data only measures tags relative to each other and to the robot, so the map's
 * overall x, y and heading need something else.
 */
public enum TagGauge {
    /** Every tag has a prior at its layout pose, so the map is pinned by the average of all tags, and one badly placed tag barely moves it. */
    AVERAGE(0),
    /**
     * One tag, the reference, is held at its layout pose. A small heading error in that one tag turns the whole map (0.5 degrees is about
     * 7 cm at 8 m), so this is for a reference tag whose pose was measured.
     */
    REFERENCE_TAG(1);

    /** The code in the binary format, which never changes. */
    public final int code;

    TagGauge(int code) {
        this.code = code;
    }
}
