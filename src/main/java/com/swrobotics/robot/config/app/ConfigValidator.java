// src/main/java/com/swrobotics/robot/config/ConfigValidator.java
package com.swrobotics.robot.config.app;

import com.swrobotics.robot.config.IOAllocation;
import com.swrobotics.robot.config.IOAllocation.CAN;
import com.swrobotics.robot.config.IOAllocation.CanId;
import com.swrobotics.robot.mechanisms.elevator.ElevatorConfig;
import com.swrobotics.robot.mechanisms.horizontalSlide.HorizontalSlideConfig;
import com.swrobotics.robot.mechanisms.intake.IntakeConfig;
import com.swrobotics.robot.mechanisms.leds.LedConfig;
import com.swrobotics.robot.mechanisms.shooter.ShooterConfig;
import com.swrobotics.robot.mechanisms.shooter.ShooterTable;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

public final class ConfigValidator {
  private ConfigValidator() {
  }

  public static void validateAll() {
    validateCanIds();
    validateElevator();
    validateLeds();
    validateShooter();
    validateHorizontalSlide();
    validateIntake();
  }

  public static void validateCanIds() {
    List<IOAllocation.CanId> allIds = List.of(
        IOAllocation.CAN.kSwerveFL.drive, IOAllocation.CAN.kSwerveFL.turn, IOAllocation.CAN.kSwerveFL.encoder,
        IOAllocation.CAN.kSwerveFR.drive, IOAllocation.CAN.kSwerveFR.turn, IOAllocation.CAN.kSwerveFR.encoder,
        IOAllocation.CAN.kSwerveBL.drive, IOAllocation.CAN.kSwerveBL.turn, IOAllocation.CAN.kSwerveBL.encoder,
        IOAllocation.CAN.kSwerveBR.drive, IOAllocation.CAN.kSwerveBR.turn, IOAllocation.CAN.kSwerveBR.encoder,
        IOAllocation.CAN.kGyro,
        IOAllocation.CAN.kElevatorLeader, IOAllocation.CAN.kElevatorFollower,
        IOAllocation.CAN.kShooterTop, IOAllocation.CAN.kShooterBottom, IOAllocation.CAN.kShooterHood,
        IOAllocation.CAN.kSlideMotor,
        IOAllocation.CAN.kIntakeRoller, IOAllocation.CAN.kIntakeCanRange,
        IOAllocation.CAN.kCandle);

    Set<String> seenBusAndId = new HashSet<>();
    for (IOAllocation.CanId canId : allIds) {
      if (canId.id() < 0 || canId.id() > 62) {
        throw new IllegalStateException("CAN ID out of valid range [0..62]: " + canId.id());
      }
      String key = canId.bus() + ":" + canId.id();
      if (!seenBusAndId.add(key)) {
        throw new IllegalStateException("Duplicate CAN ID on same bus: " + key);
      }
    }
  }

  private static void validateElevator() {
    requirePositiveFinite("Elevator.kGearRatio", ElevatorConfig.kGearRatio);
    requirePositiveFinite("Elevator.kSpoolRadiusMeters", ElevatorConfig.kSpoolRadiusMeters);
    requirePositiveFinite("Elevator.kCarriageMassKg", ElevatorConfig.kCarriageMassKg);
    requireOrderedLimits("ElevatorHeight", ElevatorConfig.kMinHeightMeters, ElevatorConfig.kMaxHeightMeters);
    requirePositiveFinite("Elevator.kSupplyCurrentLimitAmps", ElevatorConfig.kSupplyCurrentLimitAmps);
    requirePositiveFinite("Elevator.kStatorCurrentLimitAmps", ElevatorConfig.kStatorCurrentLimitAmps);
  }

  private static void validateLeds() {
    if (LedConfig.kTotalLedCount < LedConfig.kOnboardLedCount || LedConfig.kTotalLedCount > 400) {
      throw new IllegalStateException("Invalid CANdle LED count: " + LedConfig.kTotalLedCount);
    }
    requireWithin("Led.kBrightnessCap", LedConfig.kBrightnessCap, 0.0, 1.0);
  }

  private static void validateShooter() {
    requirePositiveFinite("Shooter.kFlywheelGearRatio", ShooterConfig.kFlywheelGearRatio);
    requirePositiveFinite("Shooter.kFlywheelMOI", ShooterConfig.kFlywheelMOI);
    requirePositiveFinite("Shooter.kHoodGearRatio", ShooterConfig.kHoodGearRatio);
    requirePositiveFinite("Shooter.kHoodMOI", ShooterConfig.kHoodMOI);
    requireOrderedLimits("ShooterHoodAngle", ShooterConfig.kHoodMinAngleRads, ShooterConfig.kHoodMaxAngleRads);
    new ShooterTable(ShooterConfig.kDefaultShotSamples);
  }

  private static void validateHorizontalSlide() {
    requirePositiveFinite("Slide.kGearRatio", HorizontalSlideConfig.kGearRatio);
    requirePositiveFinite("Slide.kPinionRadiusMeters", HorizontalSlideConfig.kPinionRadiusMeters);
    requirePositiveFinite("Slide.kCarriageMassKg", HorizontalSlideConfig.kCarriageMassKg);
    requireOrderedLimits("SlideExtension", HorizontalSlideConfig.kMinExtensionMeters,
        HorizontalSlideConfig.kMaxExtensionMeters);
  }

  private static void validateIntake() {
    requireFinite("Intake.kIntakeVolts", IntakeConfig.kIntakeVolts);
    requireFinite("Intake.kHoldVolts", IntakeConfig.kHoldVolts);
    requireFinite("Intake.kEjectVolts", IntakeConfig.kEjectVolts);
    requirePositiveFinite("Intake.kJamCurrentAmps", IntakeConfig.kJamCurrentAmps);
  }

  private static void requireFinite(String name, double val) {
    if (!Double.isFinite(val))
      throw new IllegalStateException("Non-finite: " + name + " = " + val);
  }

  private static void requirePositiveFinite(String name, double val) {
    requireFinite(name, val);
    if (val <= 0.0)
      throw new IllegalStateException("Must be > 0: " + name + " = " + val);
  }

  private static void requireOrderedLimits(String name, double min, double max) {
    requireFinite(name + ".min", min);
    requireFinite(name + ".max", max);
    if (min >= max)
      throw new IllegalStateException("Invalid limits for " + name);
  }

  private static void requireWithin(String name, double val, double min, double max) {
    if (val < min || val > max)
      throw new IllegalStateException(name + " out of range");
  }
}