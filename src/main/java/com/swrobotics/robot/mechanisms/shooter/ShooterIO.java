// src/main/java/com/swrobotics/robot/mechanisms/shooter/ShooterIO.java
package com.swrobotics.robot.mechanisms.shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
  @AutoLog
  public static class ShooterIOInputs {
    public double topVelocityRpm = 0.0;
    public double bottomVelocityRpm = 0.0;
    public double topAppliedVolts = 0.0;
    public double bottomAppliedVolts = 0.0;
    public double topStatorCurrentAmps = 0.0;
    public double bottomStatorCurrentAmps = 0.0;

    public double hoodAngleRads = ShooterConfig.kHoodMinAngleRads;
    public double hoodVelocityRadsPerSec = 0.0;
    public double hoodAppliedVolts = 0.0;
    public double hoodStatorCurrentAmps = 0.0;
    public boolean hoodHomed = false;
  }

  public default void updateInputs(ShooterIOInputs inputs) {
  }

  public default void setFlywheelVelocity(double topRpm, double bottomRpm) {
  }

  public default void setHoodAngle(double rads) {
  }

  public default void resetHoodPosition(double rads) {
  }

  public default void stop() {
  }
}