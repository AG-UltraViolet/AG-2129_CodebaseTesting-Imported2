// src/main/java/com/swrobotics/robot/commands/RumblePatternCommands.java
package com.swrobotics.robot.commands.misc;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.system.Timer;

public final class RumblePatternCommands {
  private static final int BPM = 140;
  private static final double EIGHTH_NOTE_SECONDS = 60.0 / BPM / 2.0; // Assume 4:4
  private static final double SIXTEENTH_NOTE_SECONDS = 60.0 / BPM / 4.0;

  private RumblePatternCommands() {
  }

  public static Command Rumble(CommandXboxController controller, double power) {
    // 1 and 3 4
    return Command.noRequirements(coroutine -> {
      try {
        rumbleBothStep(coroutine, controller, power, EIGHTH_NOTE_SECONDS);
        waitStep(coroutine, SIXTEENTH_NOTE_SECONDS);
        rumbleStep(coroutine, controller, RumbleType.LEFT_RUMBLE, power, SIXTEENTH_NOTE_SECONDS);
        rumbleStep(coroutine, controller, RumbleType.RIGHT_RUMBLE, power, SIXTEENTH_NOTE_SECONDS);
        waitStep(coroutine, SIXTEENTH_NOTE_SECONDS);
        rumbleBothStep(coroutine, controller, power, EIGHTH_NOTE_SECONDS);
      } finally {
        stopRumble(controller);
      }
    }).named("RumblePattern");
  }

  /**
   * Rumbles a controller for a specified amount of time.
   *
   * @param controller  controller to rumble
   * @param type        type of rumbling to do
   * @param amount      strength of the rumble from 0 to 1
   * @param timeSeconds seconds to rumble the controller for
   * @return rumble command
   */
  public static Command rumbleForTimeCommand(
      CommandXboxController controller, RumbleType type, double amount, double timeSeconds) {
    return Command.noRequirements(coroutine -> {
      try {
        rumbleStep(coroutine, controller, type, amount, timeSeconds);
      } finally {
        stopRumble(controller);
      }
    }).named("RumbleForTime");
  }

  private static void setRumble(CommandXboxController controller, RumbleType type, double amount) {
    // CommandXboxController.getHID() returns CommandGenericHID which exposes
    // setRumble(RumbleType, double)
    controller.getHID().setRumble(type, amount);
  }

  private static void stopRumble(CommandXboxController controller) {
    setRumble(controller, RumbleType.LEFT_RUMBLE, 0.0);
    setRumble(controller, RumbleType.RIGHT_RUMBLE, 0.0);
  }

  private static void rumbleBothStep(
      Coroutine coroutine,
      CommandXboxController controller,
      double amount,
      double durationSeconds) {
    Timer timer = new Timer();
    timer.restart();
    while (!timer.hasElapsed(durationSeconds)) {
      setRumble(controller, RumbleType.LEFT_RUMBLE, amount);
      setRumble(controller, RumbleType.RIGHT_RUMBLE, amount);
      coroutine.yield();
    }
    stopRumble(controller);
  }

  private static void rumbleStep(
      Coroutine coroutine,
      CommandXboxController controller,
      RumbleType type,
      double amount,
      double durationSeconds) {
    Timer timer = new Timer();
    timer.restart();
    while (!timer.hasElapsed(durationSeconds)) {
      setRumble(controller, type, amount);
      coroutine.yield();
    }
    stopRumble(controller);
  }

  private static void waitStep(Coroutine coroutine, double durationSeconds) {
    Timer timer = new Timer();
    timer.restart();
    while (!timer.hasElapsed(durationSeconds)) {
      coroutine.yield();
    }
  }
}