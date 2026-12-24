// src/main/java/com/swrobotics/robot/subsystems/leds/LedConfig.java
package com.swrobotics.robot.mechanisms.leds;

import com.swrobotics.robot.config.IOAllocation;

public final class LedConfig {
  public static final IOAllocation.CanId kCandleId = IOAllocation.CAN.kCandle;

  public static final int kOnboardLedCount = 8;
  // TODO: Set to 60-100 when a WS2812B GRB strip is mounted; 0 = onboard-only
  public static final int kStripLedCount = 0;
  public static final int kTotalLedCount = kOnboardLedCount + kStripLedCount;

  // Brightness cap for dim purple & thermal/current headroom under CANdle's 6A
  // ceiling
  public static final double kBrightnessCap = 0.30;

  // Animation slots
  public static final int kWaveSlot = 0;
}