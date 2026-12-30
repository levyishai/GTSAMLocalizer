package com.levyishai.gtsamlocalizer.config;

import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

class GTSAMLocalizerConfigTest {
    private static final double TOLERANCE = 1e-9;

    private static void assertPosesEqual(Pose3d expected, Pose3d actual) {
        assertEquals(0, expected.getTranslation().getDistance(actual.getTranslation()), TOLERANCE);
        assertEquals(0, expected.getRotation().relativeTo(actual.getRotation()).getAngle(), 1e-7);
    }

    /**
     * WPILib's coordinates since 2027: the origin is the field's center.
     */
    @Test
    void fieldIsTakenInItsOwnCoordinates() {
        final Field field = Field.loadField(Fields.DEFAULT_FIELD);
        final GTSAMLocalizerConfig config = GTSAMLocalizerConfig.createFromLayout(field);
        assertFalse(config.tags.isEmpty());
        assertEquals(field.getTags().size(), config.tags.size());
        for (FieldTag tag : field.getTags())
            assertPosesEqual(tag.getPose(), config.tags.get(tag.getID()).fieldToTag);
        assertEquals(field.getFieldLength(), config.fieldLengthMeters);
        assertEquals(field.getFieldWidth(), config.fieldWidthMeters);
        assertEquals(Pose2d.ZERO, config.fieldCenter);
    }

    /**
     * An origin set on the field moves the tags and the field's center together: the tags stay where they are on the field.
     */
    @Test
    void originOfTheFieldIsRespected() {
        for (Field.OriginPosition origin : Field.OriginPosition.values()) {
            final Field field = Field.loadField(Fields.DEFAULT_FIELD);
            field.setOrigin(origin);
            final GTSAMLocalizerConfig config = GTSAMLocalizerConfig.createFromLayout(field);
            for (FieldTag tag : field.getTags()) {
                final Pose3d fieldToTag = config.tags.get(tag.getID()).fieldToTag;
                assertPosesEqual(field.getTagPose(tag.getID()).orElseThrow(), fieldToTag);
                assertPosesEqual(tag.getPose(), fieldToTag.relativeTo(new Pose3d(config.fieldCenter)));
            }
        }
    }

    /**
     * With the origin at the blue alliance wall's right end, as WPILib had it until 2026, the center is half the field away, and x toward
     * blue is backwards.
     */
    @Test
    void blueOriginPutsTheCenterHalfTheFieldAway() {
        final Field field = Field.loadField(Fields.DEFAULT_FIELD);
        field.setOrigin(Field.OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE);
        final Pose2d fieldCenter = GTSAMLocalizerConfig.createFromLayout(field).fieldCenter;
        assertEquals(field.getFieldLength() / 2, fieldCenter.getX(), TOLERANCE);
        assertEquals(field.getFieldWidth() / 2, fieldCenter.getY(), TOLERANCE);
        assertEquals(-1, fieldCenter.getRotation().getCos(), TOLERANCE);
        final Pose2d blueWallCorner = fieldCenter.plus(new Transform2d(field.getFieldLength() / 2, field.getFieldWidth() / 2,
                Rotation2d.ZERO));
        assertEquals(0, blueWallCorner.getTranslation().getNorm(), TOLERANCE);
    }
}
