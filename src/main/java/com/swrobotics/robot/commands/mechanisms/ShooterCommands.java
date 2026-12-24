// src/main/java/com/swrobotics/robot/commands/mechanisms/ShooterCommands.java
package com.swrobotics.robot.commands.mechanisms;

import org.wpilib.command3.Command;

import com.swrobotics.robot.mechanisms.shooter.ShooterSubsystem;

public final class ShooterCommands {
  private ShooterCommands() {
  }

  public static Command autoAim(ShooterSubsystem shooter) {
    return shooter.run(coroutine -> {
      try {
        while (true) {
          shooter.setState(ShooterSubsystem.State.AUTO_AIM);
          coroutine.yield();
        }
      } finally {
        shooter.setState(ShooterSubsystem.State.IDLE);
      }
    }).named("ShooterAutoAim");
  }

  public static Command presetShot(
      ShooterSubsystem shooter,
      double topRpm,
      double bottomRpm,
      double hoodAngleRads) {
    return shooter.run(coroutine -> {
      try {
        while (true) {
          shooter.setManualOrPresetTargets(topRpm, bottomRpm, hoodAngleRads);
          shooter.setState(ShooterSubsystem.State.PRESET_SHOT);
          coroutine.yield();
        }
      } finally {
        shooter.setState(ShooterSubsystem.State.IDLE);
      }
    }).named("ShooterPresetShot");
  }

  public static Command stop(ShooterSubsystem shooter) {
    return shooter.run(coroutine -> {
      while (true) {
        shooter.setState(ShooterSubsystem.State.IDLE);
        coroutine.yield();
      }
    }).named("ShooterStop");
  }
}