// src/main/java/com/swrobotics/robot/commands/mechanisms/superstructureCommands/SuperstructureCommands.java
package com.swrobotics.robot.commands.mechanisms.superstructureCommands;

import org.wpilib.command3.Command;

import com.swrobotics.robot.mechanisms.elevator.ElevatorSubsystem;
import com.swrobotics.robot.mechanisms.superstructure.Superstructure;

public final class SuperstructureCommands {
  private SuperstructureCommands() {
  }

  // Matches Controlboard.java calls to
  // SuperstructureCommands.setGoal(superstructure, goal)
  public static Command setGoal(Superstructure superstructure, Superstructure.Goal goal) {
    return holdGoal(superstructure, goal);
  }

  // Coordinator command: uses Command.noRequirements(...) so it does not
  // double-claim child mechanisms
  public static Command holdGoal(Superstructure superstructure, Superstructure.Goal goal) {
    return Command.noRequirements(coroutine -> {
      try {
        while (true) {
          superstructure.requestGoal(goal);
          coroutine.yield();
        }
      } finally {
        superstructure.requestGoal(Superstructure.Goal.STOW);
      }
    }).named("SuperstructureHoldGoal");
  }

  public static Command scoreAtLevel(
      Superstructure superstructure, ElevatorSubsystem.ElevatorGoal level) {
    return Command.noRequirements(coroutine -> {
      try {
        while (true) {
          superstructure.setScoringHeight(level);
          superstructure.requestGoal(Superstructure.Goal.SCORE);
          coroutine.yield();
        }
      } finally {
        superstructure.requestGoal(Superstructure.Goal.STOW);
      }
    }).named("SuperstructureScoreAtLevel");
  }

  public static Command aimAndScoreWhenReady(Superstructure superstructure) {
    return Command.noRequirements(coroutine -> {
      try {
        while (true) {
          superstructure.requestGoal(Superstructure.Goal.SCORE);
          coroutine.yield();
        }
      } finally {
        superstructure.requestGoal(Superstructure.Goal.STOW);
      }
    }).named("SuperstructureAimAndScore");
  }
}