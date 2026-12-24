// src/main/java/com/swrobotics/robot/subsystems/intakeArm/HorizontalSlideSubsystem.java
package com.swrobotics.robot.mechanisms.horizontalSlide;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.filter.Debouncer;

public class HorizontalSlideSubsystem implements Mechanism {
  public enum State {
    RETRACTED, MID_EXTENSION, FULL_EXTENSION, STALL_SAFE_STOP, MANUAL
  }

  private final HorizontalSlideIO io;
  private final HorizontalSlideIOInputsAutoLogged inputs = new HorizontalSlideIOInputsAutoLogged();
  private final Debouncer stallDebouncer = new Debouncer(0.25, Debouncer.DebounceType.RISING);

  private State currentState = State.RETRACTED;
  private double targetMeters = HorizontalSlideConfig.kRetractedMeters;

  public HorizontalSlideSubsystem(HorizontalSlideIO io) {
    this.io = io;
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public void setState(State state) {
    this.currentState = state;
  }

  public double getExtensionMeters() {
    return inputs.positionMeters;
  }

  public boolean isAtGoal() {
    return Math.abs(inputs.positionMeters - targetMeters) <= HorizontalSlideConfig.kToleranceMeters;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("HorizontalSlide", inputs);

    boolean stalled = stallDebouncer.calculate(
        inputs.statorCurrentAmps > HorizontalSlideConfig.kStallCurrentAmps
            && Math.abs(inputs.velocityMetersPerSec) < HorizontalSlideConfig.kStallVelocityThresholdMps);

    if (stalled && currentState != State.STALL_SAFE_STOP) {
      currentState = State.STALL_SAFE_STOP;
    }

    switch (currentState) {
      case RETRACTED:
        targetMeters = HorizontalSlideConfig.kRetractedMeters;
        io.setPosition(targetMeters);
        break;
      case MID_EXTENSION:
        targetMeters = HorizontalSlideConfig.kMidExtensionMeters;
        io.setPosition(targetMeters);
        break;
      case FULL_EXTENSION:
        targetMeters = HorizontalSlideConfig.kFullExtensionMeters;
        io.setPosition(targetMeters);
        break;
      case STALL_SAFE_STOP:
        io.stop();
        break;
      case MANUAL:
        break;
    }

    Logger.recordOutput("HorizontalSlide/State", currentState.toString());
    Logger.recordOutput("HorizontalSlide/TargetMeters", targetMeters);
    Logger.recordOutput("HorizontalSlide/Stalled", stalled);
    Logger.recordOutput("HorizontalSlide/AtGoal", isAtGoal());
  }
}