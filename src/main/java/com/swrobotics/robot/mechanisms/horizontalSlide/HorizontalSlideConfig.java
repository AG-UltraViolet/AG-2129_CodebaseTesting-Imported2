package com.swrobotics.robot.mechanisms.horizontalSlide;

import com.swrobotics.robot.config.IOAllocation;

public final class HorizontalSlideConfig {
  public static final IOAllocation.CanId kMotorId = IOAllocation.CAN.kSlideMotor;

  // TODO: Update with measured CAD / hardware values
  public static final double kGearRatio = 12.0;
  public static final double kPinionRadiusMeters = 0.018;
  public static final double kCarriageMassKg = 3.5;
  public static final double kMinExtensionMeters = 0.0;
  public static final double kMaxExtensionMeters = 0.65;
  public static final double kToleranceMeters = 0.01;

  // Named positions
  public static final double kRetractedMeters = 0.0;
  public static final double kMidExtensionMeters = 0.30;
  public static final double kFullExtensionMeters = 0.60;

  // Stall detection
  public static final double kStallCurrentAmps = 45.0;
  public static final double kStallVelocityThresholdMps = 0.02;

  // TODO: Tune PID (Note: kG = 0.0 because motion is strictly horizontal)
  public static final double kP = 40.0;
  public static final double kI = 0.0;
  public static final double kD = 0.5;
  public static final double kV = 0.12;
}