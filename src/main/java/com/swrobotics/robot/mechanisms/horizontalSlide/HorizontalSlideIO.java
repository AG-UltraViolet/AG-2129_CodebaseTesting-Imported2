package com.swrobotics.robot.mechanisms.horizontalSlide;

import org.littletonrobotics.junction.AutoLog;

public interface HorizontalSlideIO {
  @AutoLog
  public static class HorizontalSlideIOInputs {
    public double positionMeters = 0.0;
    public double velocityMetersPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double statorCurrentAmps = 0.0;
  }

  public default void updateInputs(HorizontalSlideIOInputs inputs) {
  }

  public default void setPosition(double meters) {
  }

  public default void setVoltage(double volts) {
  }

  public default void zeroEncoder() {
  }

  public default void stop() {
  }
}