// src/main/java/com/swrobotics/lib/field/FieldInfo.java
package com.swrobotics.lib.field;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** Represents the information related to the layout of the game field. */
public final class FieldInfo {
  // TODO: Update these values for the 2027 field
  public static final FieldInfo BIOCORE_2027 = new FieldInfo(16.54, 8.07, FieldSymmetry.LATERAL);

  public static Alliance getAlliance() {
    return MatchState.getAlliance().orElse(null);
  }

  /**
   * Gets the forward vector relative to the current alliance driver station.
   *
   * @return alliance forward vector
   */
  public static Translation2d getAllianceForward() {
    return getAlliance() == Alliance.BLUE
        ? new Translation2d(1, 0)
        : new Translation2d(-1, 0);
  }

  /**
   * Gets the angle pointing forward relative to the current alliance driver
   * station.
   *
   * @return alliance forward angle
   */
  public static Rotation2d getAllianceForwardAngle() {
    return getAlliance() == Alliance.BLUE
        ? new Rotation2d()
        : Rotation2d.fromRadians(Math.PI);
  }

  /**
   * Gets the reverse vector relative to the current alliance driver station.
   *
   * @return alliance reverse vector
   */
  public static Translation2d getAllianceReverse() {
    return getAllianceForward().unaryMinus();
  }

  /**
   * Gets the angle pointing reverse relative to the current alliance driver
   * station.
   *
   * @return alliance reverse angle
   */
  public static Rotation2d getAllianceReverseAngle() {
    return getAlliance() == Alliance.BLUE
        ? Rotation2d.fromRadians(Math.PI)
        : new Rotation2d();
  }

  private final Translation2d size;
  private final FieldSymmetry symmetry;

  public FieldInfo(double width, double height, FieldSymmetry symmetry) {
    size = new Translation2d(width, height);
    this.symmetry = symmetry;
  }

  /**
   * Gets the size of the field in meters.
   *
   * @return size in meters
   */
  public Translation2d getSize() {
    return size;
  }

  /**
   * Gets the width of the field in meters. This is the horizontal distance
   * relative to the
   * scoring table.
   *
   * @return width in meters
   */
  public double getWidth() {
    return size.getX();
  }

  /**
   * Gets the height of the field in meters. This is the vertical distance
   * relative to the scoring
   * table.
   *
   * @return height in meters
   */
  public double getHeight() {
    return size.getY();
  }

  /**
   * Gets the center position of the field in meters.
   *
   * @return center position in meters
   */
  public Translation2d getCenter() {
    return size.div(2);
  }

  /**
   * Gets the type of symmetry for the two halves of the field.
   *
   * @return alliance symmetry
   */
  public FieldSymmetry getSymmetry() {
    return symmetry;
  }

  /**
   * Flips a pose to be relative to the current alliance. This is equivalent to
   * {@code
   * getSymmetry().flipForAlliance(bluePose, this)}.
   *
   * @param bluePose pose as if the robot was on blue alliance
   * @return pose relative to the current alliance
   */
  public Pose2d flipPoseForAlliance(Pose2d bluePose) {
    return symmetry.flipForAlliance(bluePose, this);
  }

  @Override
  public String toString() {
    return "FieldInfo{" + "size=" + size + ", symmetry=" + symmetry + '}';
  }
}