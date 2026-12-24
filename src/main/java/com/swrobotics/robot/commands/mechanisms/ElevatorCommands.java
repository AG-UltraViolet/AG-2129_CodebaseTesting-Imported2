// src/main/java/com/swrobotics/robot/commands/mechanisms/ElevatorCommands.java
package com.swrobotics.robot.commands.mechanisms;

import org.wpilib.command3.Command;

import com.swrobotics.robot.mechanisms.elevator.ElevatorSubsystem;

public final class ElevatorCommands {
  private ElevatorCommands() {
  }

  public static Command homeAtBottom(ElevatorSubsystem elevator) {
    return elevator.run(coroutine -> {
      try {
        elevator.startHoming();
        double elapsed = 0.0;
        final double timeoutSec = 4.0;
        while (!elevator.isHomed() && elapsed < timeoutSec) {
          coroutine.yield();
          elapsed += 0.02;
        }
      } finally {
        if (!elevator.isHomed()) {
          elevator.stopElevator();
        }
      }
    }).named("ElevatorHomeAtBottom");
  }

  public static Command goToGoal(ElevatorSubsystem elevator, ElevatorSubsystem.ElevatorGoal goal) {
    return elevator.run(coroutine -> {
      try {
        elevator.setGoal(goal);
        double elapsed = 0.0;
        final double timeoutSec = 3.5;
        while (!elevator.atGoal() && elapsed < timeoutSec) {
          coroutine.yield();
          elapsed += 0.02;
        }
      } finally {
        elevator.setGoal(elevator.getGoal());
      }
    }).named("ElevatorGoToGoal");
  }

  public static Command jog(ElevatorSubsystem elevator, double volts) {
    return elevator.run(coroutine -> {
      try {
        while (true) {
          elevator.jogVoltage(volts);
          coroutine.yield();
        }
      } finally {
        elevator.setGoal(elevator.getGoal());
      }
    }).named("ElevatorJog");
  }

  public static Command holdCurrentGoal(ElevatorSubsystem elevator) {
    return elevator.run(coroutine -> {
      try {
        while (true) {
          elevator.setGoal(elevator.getGoal());
          coroutine.yield();
        }
      } finally {
        elevator.stopElevator();
      }
    }).named("ElevatorHoldGoal");
  }
}