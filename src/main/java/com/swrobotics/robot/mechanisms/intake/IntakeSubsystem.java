// src/main/java/com/swrobotics/robot/subsystems/intake/IntakeSubsystem.java
package com.swrobotics.robot.mechanisms.intake;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.filter.Debouncer;

public class IntakeSubsystem implements Mechanism {
  public enum State {
    STOWED_IDLE, INTAKING, HOLDING, EJECTING, JAM_RECOVERY
  }

  public enum PossessionStatus {
    SENSOR_CONFIRMED, CURRENT_ESTIMATE, NONE, UNKNOWN
  }

  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
  private final Debouncer sensorDebouncer = new Debouncer(IntakeConfig.kPossessionDebounceSeconds,
      Debouncer.DebounceType.BOTH);
  private final Debouncer jamDebouncer = new Debouncer(0.25, Debouncer.DebounceType.RISING);

  private State currentState = State.STOWED_IDLE;
  private PossessionStatus possessionStatus = PossessionStatus.UNKNOWN;
  private int jamRecoveryTicks = 0;

  public IntakeSubsystem(IntakeIO io) {
    this.io = io;
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public void setState(State state) {
    this.currentState = state;
  }

  public PossessionStatus getPossessionStatus() {
    return possessionStatus;
  }

  public boolean hasGamePiece() {
    return possessionStatus == PossessionStatus.SENSOR_CONFIRMED
        || possessionStatus == PossessionStatus.CURRENT_ESTIMATE;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);

    if (IntakeConfig.kHasCanRange && inputs.canRangeConnected) {
      boolean detected = sensorDebouncer.calculate(
          inputs.canRangeDistanceMeters <= IntakeConfig.kCanRangeDetectThresholdMeters);
      possessionStatus = detected ? PossessionStatus.SENSOR_CONFIRMED : PossessionStatus.NONE;
    } else if (currentState == State.INTAKING || currentState == State.HOLDING) {
      boolean currentSpike = inputs.rollerStatorCurrentAmps >= IntakeConfig.kPossessionCurrentAmps;
      possessionStatus = currentSpike ? PossessionStatus.CURRENT_ESTIMATE : PossessionStatus.UNKNOWN;
    } else {
      possessionStatus = PossessionStatus.UNKNOWN;
    }

    boolean jammed = jamDebouncer.calculate(
        currentState == State.INTAKING && inputs.rollerStatorCurrentAmps >= IntakeConfig.kJamCurrentAmps);
    if (jammed) {
      currentState = State.JAM_RECOVERY;
      jamRecoveryTicks = 15; // 300ms bounded reverse pulse
    }

    switch (currentState) {
      case STOWED_IDLE:
        io.stop();
        break;
      case INTAKING:
        if (hasGamePiece()) {
          currentState = State.HOLDING;
          io.setRollerVoltage(IntakeConfig.kHoldVolts);
        } else {
          io.setRollerVoltage(IntakeConfig.kIntakeVolts);
        }
        break;
      case HOLDING:
        io.setRollerVoltage(IntakeConfig.kHoldVolts);
        break;
      case EJECTING:
        io.setRollerVoltage(IntakeConfig.kEjectVolts);
        break;
      case JAM_RECOVERY:
        io.setRollerVoltage(IntakeConfig.kEjectVolts * 0.6);
        if (--jamRecoveryTicks <= 0) {
          currentState = State.INTAKING;
        }
        break;
    }

    Logger.recordOutput("Intake/State", currentState.toString());
    Logger.recordOutput("Intake/PossessionStatus", possessionStatus.toString());
  }
}