// src/main/java/com/swrobotics/robot/subsystems/leds/LedIO.java
package com.swrobotics.robot.mechanisms.leds;

import org.littletonrobotics.junction.AutoLog;

public interface LedIO {
  @AutoLog
  class LedIOInputs {
    public boolean connected = false;
    public String appliedPattern = "NONE";
  }

  default void updateInputs(LedIOInputs inputs) {
  }

  default void applyPattern(LedSubsystem.LedState state) {
  }
}