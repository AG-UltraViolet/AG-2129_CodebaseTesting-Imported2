package com.swrobotics.robot.mechanisms.intake;

import com.swrobotics.robot.config.IOAllocation;

public final class IntakeConfig {
  public static final IOAllocation.CanId kRollerId = IOAllocation.CAN.kIntakeRoller;
  public static final IOAllocation.CanId kCanRangeId = IOAllocation.CAN.kIntakeCanRange;

  // Topology flag: set true if a deploy pivot motor is fitted
  public static final boolean kHasDeployPivot = false;
  public static final boolean kHasCanRange = true;

  // Roller speeds & thresholds
  public static final double kIntakeVolts = 9.0;
  public static final double kHoldVolts = 1.5;
  public static final double kEjectVolts = -8.0;
  public static final double kJamCurrentAmps = 40.0;
  public static final double kPossessionCurrentAmps = 22.0;

  // CANrange possession detection
  public static final double kCanRangeDetectThresholdMeters = 0.14;
  public static final double kPossessionDebounceSeconds = 0.08;
}