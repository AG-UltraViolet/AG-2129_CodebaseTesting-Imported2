// src/main/java/com/swrobotics/robot/subsystems/superstructure/Superstructure.java
package com.swrobotics.robot.mechanisms.superstructure;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Timer;

import com.swrobotics.robot.mechanisms.elevator.ElevatorSubsystem;
import com.swrobotics.robot.mechanisms.horizontalSlide.HorizontalSlideSubsystem;
import com.swrobotics.robot.mechanisms.intake.IntakeSubsystem;
import com.swrobotics.robot.mechanisms.leds.LedSubsystem;
import com.swrobotics.robot.mechanisms.shooter.ShooterSubsystem;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

public class Superstructure implements Mechanism {
  public enum Goal {
    STOW, INTAKE, PREPARE_SHOT, AIM, SCORE, EJECT, SAFE_STOP
  }

  private final ShooterSubsystem shooter;
  private final HorizontalSlideSubsystem slide;
  private final IntakeSubsystem intake;
  private final ElevatorSubsystem elevator;
  private final LedSubsystem leds;

  @SuppressWarnings("unused")
  private final Supplier<Pose2d> robotPoseSupplier;
  private BooleanSupplier feederReadySupplier = () -> true;

  private Goal requestedGoal = Goal.STOW;
  private ElevatorSubsystem.ElevatorGoal scoringHeight = ElevatorSubsystem.ElevatorGoal.L2;
  private String activePhase = "INIT";
  private String blockingReason = "NONE";
  private double goalStartTimestamp = 0.0;

  public Superstructure(
      ShooterSubsystem shooter,
      HorizontalSlideSubsystem slide,
      IntakeSubsystem intake,
      ElevatorSubsystem elevator,
      LedSubsystem leds,
      Supplier<Pose2d> robotPoseSupplier) {
    this.shooter = shooter;
    this.slide = slide;
    this.intake = intake;
    this.elevator = elevator;
    this.leds = leds;
    this.robotPoseSupplier = robotPoseSupplier;
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public void setFeederReadySupplier(BooleanSupplier feederReadySupplier) {
    this.feederReadySupplier = feederReadySupplier;
  }

  public void requestGoal(Goal goal) {
    if (goal != requestedGoal) {
      requestedGoal = goal;
      goalStartTimestamp = Timer.getTimestamp();
    }
  }

  public void setScoringHeight(ElevatorSubsystem.ElevatorGoal height) {
    if (height != null) {
      this.scoringHeight = height;
    }
  }

  public Goal getRequestedGoal() {
    return requestedGoal;
  }

  public boolean isReadyToScore() {
    return shooter.isReady() && elevator.atGoal() && feederReadySupplier.getAsBoolean();
  }

  public void periodic() {
    blockingReason = "NONE";
    double elapsed = Timer.getTimestamp() - goalStartTimestamp;

    switch (requestedGoal) {
      case SAFE_STOP -> {
        activePhase = "SAFE_STOP_HOLD";
        shooter.setState(ShooterSubsystem.State.IDLE);
        intake.setState(IntakeSubsystem.State.STOWED_IDLE);
        elevator.stopElevator();
      }
      case STOW -> {
        slide.setState(HorizontalSlideSubsystem.State.RETRACTED);
        if (!slide.isAtGoal() && elapsed < SuperstructureConfig.kSlideRetractTimeoutSec) {
          activePhase = "RETRACTING_SLIDE_FIRST";
          blockingReason = "WAITING_FOR_SLIDE_RETRACTION";
        } else {
          activePhase = "STOWING_ELEVATOR";
          elevator.setGoal(ElevatorSubsystem.ElevatorGoal.STOW);
          shooter.setState(ShooterSubsystem.State.IDLE);
          if (!intake.hasGamePiece()) {
            intake.setState(IntakeSubsystem.State.STOWED_IDLE);
          }
        }
      }
      case INTAKE -> {
        activePhase = "INTAKING";
        slide.setState(HorizontalSlideSubsystem.State.RETRACTED);
        elevator.setGoal(ElevatorSubsystem.ElevatorGoal.STOW);
        intake.setState(IntakeSubsystem.State.INTAKING);
      }
      case PREPARE_SHOT, AIM -> {
        activePhase = "AIMING_AND_ELEVATING";
        if (slide.getExtensionMeters() > 0.03) {
          slide.setState(HorizontalSlideSubsystem.State.RETRACTED);
          blockingReason = "SLIDE_NOT_RETRACTED";
        } else {
          elevator.setGoal(scoringHeight);
          shooter.setState(ShooterSubsystem.State.AUTO_AIM);
        }
      }
      case SCORE -> {
        shooter.setState(ShooterSubsystem.State.AUTO_AIM);
        if (slide.getExtensionMeters() > 0.03) {
          slide.setState(HorizontalSlideSubsystem.State.RETRACTED);
          blockingReason = "SLIDE_NOT_RETRACTED";
        } else {
          elevator.setGoal(scoringHeight);
          if (isReadyToScore()) {
            activePhase = "FEEDING_SHOT";
            intake.setState(IntakeSubsystem.State.EJECTING);
          } else {
            activePhase = "GATED_WAITING_FOR_READY";
            blockingReason = !elevator.atGoal() ? "ELEVATOR_NOT_AT_GOAL" : "SHOOTER_NOT_READY";
            if (elapsed > SuperstructureConfig.kElevatorMoveTimeoutSec) {
              activePhase = "SCORE_TIMEOUT_FALLBACK_STOW";
              requestGoal(Goal.STOW);
            }
          }
        }
      }
      case EJECT -> {
        activePhase = "EJECTING_GAME_PIECE";
        intake.setState(IntakeSubsystem.State.EJECTING);
      }
    }

    updateLeds();

    Logger.recordOutput("Superstructure/RequestedGoal", requestedGoal.name());
    Logger.recordOutput("Superstructure/ActivePhase", activePhase);
    Logger.recordOutput("Superstructure/BlockingReason", blockingReason);
    Logger.recordOutput("Superstructure/ReadyToScore", isReadyToScore());
  }

  private void updateLeds() {
    LedSubsystem.LedState state;
    if (RobotState.isDisabled()) {
      state = LedSubsystem.LedState.DISABLED_WAVE;
    } else if (requestedGoal == Goal.SAFE_STOP) {
      state = LedSubsystem.LedState.FAULT;
    } else if (isReadyToScore()) {
      state = LedSubsystem.LedState.SHOOTER_READY;
    } else if (intake.hasGamePiece()) {
      state = LedSubsystem.LedState.INTAKE_HAS_PIECE;
    } else {
      state = LedSubsystem.LedState.ENABLED_WAVE;
    }
    leds.setDesiredState(state);
  }
}