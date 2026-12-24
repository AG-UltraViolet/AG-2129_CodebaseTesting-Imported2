// src/main/java/com/swrobotics/robot/subsystems/elevator/ElevatorIO.java
package com.swrobotics.robot.mechanisms.elevator;

import org.littletonrobotics.junction.AutoLog;

public interface ElevatorIO {
  @AutoLog
  class ElevatorIOInputs {
    public boolean leaderConnected = false;
    public boolean followerConnected = false;
    public boolean homed = false;
    public double positionMeters = 0.0;
    public double velocityMetersPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double statorCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  default void updateInputs(ElevatorIOInputs inputs) {
  }

  default void setMotionMagicPosition(double meters) {
  }

  default void setVoltage(double volts) {
  }

  default void zeroAtBottom() {
  }

  default void stop() {
  }
}