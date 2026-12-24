// src/main/java/com/swrobotics/robot/commands/mechanisms/LedCommands.java
package com.swrobotics.robot.commands.mechanisms;

import org.wpilib.command3.Command;

import com.swrobotics.robot.mechanisms.leds.LedSubsystem;

public final class LedCommands {
  private LedCommands() {
  }

  public static Command setState(LedSubsystem leds, LedSubsystem.LedState state) {
    return leds.run(coroutine -> {
      while (true) {
        leds.setDesiredState(state);
        coroutine.yield();
      }
    }).named("LedSetState");
  }
}