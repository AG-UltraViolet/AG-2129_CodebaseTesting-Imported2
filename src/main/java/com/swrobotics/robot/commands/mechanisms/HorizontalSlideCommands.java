// src/main/java/com/swrobotics/robot/commands/mechanisms/HorizontalSlideCommands.java
package com.swrobotics.robot.commands.mechanisms;

import org.wpilib.command3.Command;

import com.swrobotics.robot.mechanisms.horizontalSlide.HorizontalSlideSubsystem;

public final class HorizontalSlideCommands {
  private HorizontalSlideCommands() {
  }

  public static Command goToState(
      HorizontalSlideSubsystem slide, HorizontalSlideSubsystem.State state) {
    return slide.run(coroutine -> {
      try {
        slide.setState(state);
        double elapsed = 0.0;
        final double timeoutSec = 2.5;
        while (!slide.isAtGoal() && elapsed < timeoutSec) {
          coroutine.yield();
          elapsed += 0.02;
        }
      } finally {
        if (!slide.isAtGoal()) {
          slide.setState(HorizontalSlideSubsystem.State.RETRACTED);
        }
      }
    }).named("HorizontalSlideGoToState");
  }
}