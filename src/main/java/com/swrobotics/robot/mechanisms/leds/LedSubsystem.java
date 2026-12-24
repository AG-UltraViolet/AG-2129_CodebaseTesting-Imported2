// src/main/java/com/swrobotics/robot/subsystems/leds/LedSubsystem.java
package com.swrobotics.robot.mechanisms.leds;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

public class LedSubsystem implements Mechanism {
  public enum LedState {
    DISABLED_WAVE(0),
    ENABLED_WAVE(1),
    INTAKE_HAS_PIECE(2),
    SHOOTER_READY(3),
    FAULT(4);

    public final int priority;

    LedState(int priority) {
      this.priority = priority;
    }
  }

  private final LedIO io;
  private final LedIOInputsAutoLogged inputs = new LedIOInputsAutoLogged();

  private LedState desiredState = LedState.DISABLED_WAVE;
  private LedState lastSentState = null;

  public LedSubsystem(LedIO io) {
    this.io = io;
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public void setDesiredState(LedState state) {
    if (state != null) {
      this.desiredState = state;
    }
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("LEDs", inputs);

    if (desiredState != lastSentState) {
      io.applyPattern(desiredState);
      lastSentState = desiredState;
    }

    Logger.recordOutput("LEDs/DesiredState", desiredState.name());
    Logger.recordOutput("LEDs/Connected", inputs.connected);
  }
}