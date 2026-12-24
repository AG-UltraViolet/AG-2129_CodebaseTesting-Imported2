// src/main/java/com/swrobotics/robot/commands/mechanisms/IntakeCommands.java
package com.swrobotics.robot.commands.mechanisms;

import org.wpilib.command3.Command;

import com.swrobotics.robot.mechanisms.intake.IntakeSubsystem;

import static org.wpilib.units.Units.Seconds;

public final class IntakeCommands {
  private IntakeCommands() {
  }

  public static Command intakeUntilPossessed(IntakeSubsystem intake) {
    return intake.run(co -> {
      intake.setState(IntakeSubsystem.State.INTAKING);
      co.waitUntil(intake::hasGamePiece, Seconds.of(5.0));

      // If waitUntil returned because of the 5 s timeout, stow the intake
      if (!intake.hasGamePiece()) {
        intake.setState(IntakeSubsystem.State.STOWED_IDLE);
      }
    })
        // TODO: confirm cancel/exit hook method on NeedsNameBuilderStage via
        // autocomplete
        // if you also need to stow when externally canceled before timeout (Command
        // defines onCancel()).
        .named("IntakeGamePiece");
  }

  public static Command eject(IntakeSubsystem intake) {
    return intake.runRepeatedly(() -> intake.setState(IntakeSubsystem.State.EJECTING))
        // TODO: attach cancel/exit hook on NeedsNameBuilderStage (or implement
        // Command.onCancel())
        // to call intake.setState(IntakeSubsystem.State.STOWED_IDLE) when canceled.
        .named("IntakeEject");
  }

  public static Command stop(IntakeSubsystem intake) {
    // No yield/await inside run() -> behaves like Commands.runOnce()
    return intake.run(co -> intake.setState(IntakeSubsystem.State.STOWED_IDLE))
        .named("IntakeStop");
  }
}