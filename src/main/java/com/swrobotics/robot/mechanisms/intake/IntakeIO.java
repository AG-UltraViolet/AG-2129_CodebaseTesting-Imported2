package com.swrobotics.robot.mechanisms.intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {
  @AutoLog
  public static class IntakeIOInputs {
    public double rollerVelocityRpm = 0.0;
    public double rollerAppliedVolts = 0.0;
    public double rollerStatorCurrentAmps = 0.0;

    public double canRangeDistanceMeters = Double.POSITIVE_INFINITY;
    public boolean canRangeConnected = false;
  }

  public default void updateInputs(IntakeIOInputs inputs) {
  }

  public default void setRollerVoltage(double volts) {
  }

  public default void stop() {
  }
}