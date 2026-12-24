// src/main/java/com/swrobotics/robot/subsystems/elevator/ElevatorConfig.java
package com.swrobotics.robot.mechanisms.elevator;

import com.swrobotics.robot.config.IOAllocation;

public final class ElevatorConfig {
  public static final IOAllocation.CanId kLeaderId = IOAllocation.CAN.kElevatorLeader;
  public static final IOAllocation.CanId kFollowerId = IOAllocation.CAN.kElevatorFollower;

  // TODO: Replace all placeholders with CAD / measured hardware values
  public static final boolean kFollowerOpposed = true;
  public static final double kGearRatio = 9.0;
  public static final double kSpoolRadiusMeters = 0.022;
  public static final double kCarriageMassKg = 8.0;

  public static final double kMinHeightMeters = 0.0;
  public static final double kMaxHeightMeters = 1.65;
  public static final double kToleranceMeters = 0.02;
  public static final double kSlideSafeMaxHeightMeters = 0.12;

  // Goal heights (L1..L4, ALT_L1, ALT_L2 — placeholders until measured)
  public static final double kStowMeters = 0.0;
  public static final double kL1Meters = 0.35;
  public static final double kL2Meters = 0.65;
  public static final double kL3Meters = 1.05;
  public static final double kL4Meters = 1.55;
  public static final double kAltL1Meters = 0.42;
  public static final double kAltL2Meters = 0.75;

  // Current limits
  public static final double kSupplyCurrentLimitAmps = 60.0;
  public static final double kStatorCurrentLimitAmps = 90.0;

  // Homing
  public static final double kHomingVolts = -2.0;
  public static final double kHomingStallCurrentAmps = 35.0;
  public static final double kHomingStallVelocityMps = 0.02;
  public static final double kHomingDebounceSec = 0.20;

  // Motion Magic TorqueCurrentFOC Slot 0 gains
  public static final double kS = 6.0;
  public static final double kV = 0.0;
  public static final double kA = 0.0;
  public static final double kG = 22.0;
  public static final double kP = 120.0;
  public static final double kI = 0.0;
  public static final double kD = 12.0;

  public static final double kCruiseVelocityRotPerSec = 18.0;
  public static final double kAccelerationRotPerSec2 = 65.0;
  public static final double kJerkRotPerSec3 = 0.0;
}