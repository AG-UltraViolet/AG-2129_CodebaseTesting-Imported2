// src/main/java/com/swrobotics/robot/subsystems/leds/LedIOSim.java
package com.swrobotics.robot.mechanisms.leds;

public class LedIOSim implements LedIO {
  private String pattern = "DISABLED_WAVE";

  @Override
  public void updateInputs(LedIOInputs inputs) {
    inputs.connected = true;
    inputs.appliedPattern = pattern;
  }

  @Override
  public void applyPattern(LedSubsystem.LedState state) {
    pattern = state.name();
  }
}