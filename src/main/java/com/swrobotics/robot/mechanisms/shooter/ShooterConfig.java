package com.swrobotics.robot.mechanisms.shooter;

import com.swrobotics.robot.config.IOAllocation;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.UnitConversions;

import java.util.List;

public final class ShooterConfig {
  public static final IOAllocation.CanId kTopFlywheelId = IOAllocation.CAN.kShooterTop;
  public static final IOAllocation.CanId kBottomFlywheelId = IOAllocation.CAN.kShooterBottom;
  public static final IOAllocation.CanId kHoodId = IOAllocation.CAN.kShooterHood;

  // TODO: Update with measured CAD / hardware values
  public static final double kFlywheelGearRatio = 1.0;
  public static final double kFlywheelMOI = 0.005; // kg*m^2
  public static final double kFlywheelToleranceRpm = 75.0;

  // Adjustable Hood Geometry & Limits
  public static final double kHoodGearRatio = 100.0;
  public static final double kHoodLengthMeters = 0.25;
  public static final double kHoodMassKg = 1.8;
  public static final double kHoodMOI = 0.04; // kg*m^2
  public static final double kHoodMinAngleRads = UnitConversions.degreesToRadians(15.0);
  public static final double kHoodMaxAngleRads = UnitConversions.degreesToRadians(65.0);
  public static final double kHoodToleranceRads = UnitConversions.degreesToRadians(0.75);

  // Readiness Settling & Release Offset
  public static final double kReadySettleSeconds = 0.12;
  public static final Translation2d kReleaseOffsetRobotFrame = new Translation2d(-0.15, 0.0); // meters from robot
                                                                                              // center

  // TODO: Tune PID / Feedforward on real hardware
  public static final double kFlywheelP = 0.12;
  public static final double kFlywheelI = 0.0;
  public static final double kFlywheelD = 0.0;
  public static final double kFlywheelV = 0.12; // Volts per RPS

  public static final double kHoodP = 35.0;
  public static final double kHoodI = 0.0;
  public static final double kHoodD = 0.5;
  public static final double kHoodG = 0.18; // Gravity feedforward (Volts)

  // UNVERIFIED pre-season calibration samples: (distanceMeters, topRpm,
  // bottomRpm, hoodAngleRads, flightTimeSec)
  public static final List<ShooterTable.Sample> kDefaultShotSamples = List.of(
      new ShooterTable.Sample(1.50, 2800.0, 2800.0, UnitConversions.degreesToRadians(58.0), 0.35),
      new ShooterTable.Sample(2.50, 3300.0, 3300.0, UnitConversions.degreesToRadians(46.0), 0.52),
      new ShooterTable.Sample(3.50, 3850.0, 3850.0, UnitConversions.degreesToRadians(36.0), 0.70),
      new ShooterTable.Sample(4.50, 4400.0, 4400.0, UnitConversions.degreesToRadians(28.0), 0.90),
      new ShooterTable.Sample(5.50, 5000.0, 5000.0, UnitConversions.degreesToRadians(22.0), 1.12));
}