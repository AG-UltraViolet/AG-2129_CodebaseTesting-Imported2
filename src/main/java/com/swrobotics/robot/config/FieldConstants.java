package com.swrobotics.robot.config;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.UnitConversions;

public final class FieldConstants {
    // TODO: Update these with the official 2027 FRC field dimensions
    public static final double kFieldLengthMeters = UnitConversions.inchesToMeters(651.223);
    public static final double kFieldWidthMeters = UnitConversions.inchesToMeters(323.277);

    // All poses must be defined relative to the Blue Alliance origin.
    // Use Util.Field.flip() to get the Red Alliance equivalent.
    public static final Pose2d kExampleScoringTargetBlue = new Pose2d(
        new Translation2d(1.5, 5.0), 
        Rotation2d.fromDegrees(180)
    );
}