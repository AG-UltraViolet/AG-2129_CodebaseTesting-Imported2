package com.swrobotics.robot.mechanisms.vision;

import org.wpilib.math.util.UnitConversions;

import com.swrobotics.robot.mechanisms.vision.limelight.LimelightCamera;

public class VisionConfig {

  // Vision
  public static final double kVisionMT2SpeedThreshold = 0.2; // m/s

  // This will be different for each lens type, cameras with same lens should
  // have the same config
  public static final LimelightCamera.Config kLimelightConfig = new LimelightCamera.Config(
      // These were tuned at MURA using red alliance speaker AprilTags
      2,
      0.00197,
      0.002,
      0.00117);

  public static final LimelightCamera.MountingLocation kLimelightBackLocation = new LimelightCamera.MountingLocation(
      UnitConversions.inchesToMeters(9.7), UnitConversions.inchesToMeters(4.75), UnitConversions.inchesToMeters(13.81), // z
                                                                                                                        // x
                                                                                                                        // y?
                                                                                                                        // jonah
                                                                                                                        // lowkey
                                                                                                                        // weird
      // Degrees CCW
      0, 15, 180);

  public static final LimelightCamera.MountingLocation kLimelightRightLocation = new LimelightCamera.MountingLocation(
      UnitConversions.inchesToMeters(10.05), UnitConversions.inchesToMeters(-12.3503),
      UnitConversions.inchesToMeters(9.502),
      // Degrees CCW
      0, 0, 90

  );

  public static final LimelightCamera.MountingLocation kLimelightFrontLocation = new LimelightCamera.MountingLocation(
      UnitConversions.inchesToMeters(9.92), UnitConversions.inchesToMeters(0), UnitConversions.inchesToMeters(13.81),
      0, 15, 0);
}
