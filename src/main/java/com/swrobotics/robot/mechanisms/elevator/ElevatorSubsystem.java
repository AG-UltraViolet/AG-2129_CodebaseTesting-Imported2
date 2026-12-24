// src/main/java/com/swrobotics/robot/subsystems/elevator/ElevatorSubsystem.java
package com.swrobotics.robot.mechanisms.elevator;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.filter.Debouncer;

public class ElevatorSubsystem implements Mechanism {
  public enum ElevatorGoal {
    STOW(ElevatorConfig.kStowMeters),
    L1(ElevatorConfig.kL1Meters),
    L2(ElevatorConfig.kL2Meters),
    L3(ElevatorConfig.kL3Meters),
    L4(ElevatorConfig.kL4Meters),
    ALT_L1(ElevatorConfig.kAltL1Meters),
    ALT_L2(ElevatorConfig.kAltL2Meters);

    public final double heightMeters;

    ElevatorGoal(double heightMeters) {
      this.heightMeters = heightMeters;
    }
  }

  public enum Mode {
    HOMING, CLOSED_LOOP, MANUAL_JOG, STOPPED
  }

  private final ElevatorIO io;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
  private final Debouncer homingDebouncer = new Debouncer(ElevatorConfig.kHomingDebounceSec,
      Debouncer.DebounceType.RISING);

  private Mode mode = Mode.STOPPED;
  private ElevatorGoal goal = ElevatorGoal.STOW;
  private double manualVolts = 0.0;

  public ElevatorSubsystem(ElevatorIO io) {
    this.io = io;
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public boolean isHomed() {
    return inputs.homed;
  }

  public double getHeightMeters() {
    return inputs.positionMeters;
  }

  public ElevatorGoal getGoal() {
    return goal;
  }

  public boolean atGoal() {
    return inputs.homed
        && Math.abs(inputs.positionMeters - goal.heightMeters) <= ElevatorConfig.kToleranceMeters;
  }

  public void startHoming() {
    mode = Mode.HOMING;
  }

  public void setGoal(ElevatorGoal goal) {
    this.goal = goal;
    if (inputs.homed) {
      mode = Mode.CLOSED_LOOP;
    }
  }

  public void jogVoltage(double volts) {
    if (!inputs.homed)
      return;
    manualVolts = volts;
    mode = Mode.MANUAL_JOG;
  }

  public void stopElevator() {
    manualVolts = 0.0;
    mode = Mode.STOPPED;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator", inputs);

    switch (mode) {
      case HOMING -> {
        io.setVoltage(ElevatorConfig.kHomingVolts);
        boolean stalled = homingDebouncer.calculate(
            Math.abs(inputs.statorCurrentAmps) >= ElevatorConfig.kHomingStallCurrentAmps
                && Math.abs(inputs.velocityMetersPerSec) <= ElevatorConfig.kHomingStallVelocityMps);
        if (stalled) {
          io.stop();
          io.zeroAtBottom();
          mode = Mode.CLOSED_LOOP;
        }
      }
      case CLOSED_LOOP -> {
        if (!inputs.homed) {
          io.stop();
        } else {
          io.setMotionMagicPosition(goal.heightMeters);
        }
      }
      case MANUAL_JOG -> {
        if (!inputs.homed) {
          io.stop();
        } else {
          io.setVoltage(manualVolts);
        }
      }
      case STOPPED -> io.stop();
    }

    Logger.recordOutput("Elevator/Mode", mode.name());
    Logger.recordOutput("Elevator/Goal", goal.name());
    Logger.recordOutput("Elevator/TargetMeters", goal.heightMeters);
    Logger.recordOutput("Elevator/AtGoal", atGoal());
  }
}