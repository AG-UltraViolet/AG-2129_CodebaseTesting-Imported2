// src/main/java/com/swrobotics/robot/subsystems/leds/LedIOReal.java
package com.swrobotics.robot.mechanisms.leds;

import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.EmptyAnimation;
import com.ctre.phoenix6.controls.LarsonAnimation;
import com.ctre.phoenix6.controls.SingleFadeAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.hardware.core.CoreCANdle;
import com.ctre.phoenix6.signals.LarsonBounceValue;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StripTypeValue;

public class LedIOReal implements LedIO {
  private final CoreCANdle candle = LedConfig.kCandleId.createCoreCANdle();

  private final RGBWColor purple = new RGBWColor(140, 0, 255, 0);
  private final RGBWColor green = new RGBWColor(0, 255, 40, 0);
  private final RGBWColor white = new RGBWColor(255, 255, 255, 0);
  private final RGBWColor red = new RGBWColor(255, 0, 0, 0);

  private String lastApplied = "INIT";

  public LedIOReal() {
    CANdleConfiguration cfg = new CANdleConfiguration();
    cfg.LED.StripType = StripTypeValue.GRB;
    cfg.LED.BrightnessScalar = LedConfig.kBrightnessCap;
    candle.getConfigurator().apply(cfg);
    applyPattern(LedSubsystem.LedState.DISABLED_WAVE);
  }

  @Override
  public void updateInputs(LedIOInputs inputs) {
    inputs.connected = candle.isConnected();
    inputs.appliedPattern = lastApplied;
  }

  @Override
  public void applyPattern(LedSubsystem.LedState state) {
    int endIdx = Math.max(LedConfig.kOnboardLedCount - 1, LedConfig.kTotalLedCount - 1);
    candle.setControl(new EmptyAnimation(LedConfig.kWaveSlot));

    switch (state) {
      case DISABLED_WAVE -> {
        // UNVERIFIED 26.3.1 builder names: verify LarsonAnimation/SingleFadeAnimation
        // signatures in JARs
        candle.setControl(new LarsonAnimation(0, endIdx)
            .withSlot(LedConfig.kWaveSlot)
            .withColor(purple)
            .withBounceMode(LarsonBounceValue.Back));
        lastApplied = "DISABLED_WAVE";
      }
      case ENABLED_WAVE -> {
        candle.setControl(new SingleFadeAnimation(0, endIdx)
            .withSlot(LedConfig.kWaveSlot)
            .withColor(purple));
        lastApplied = "ENABLED_WAVE";
      }
      case INTAKE_HAS_PIECE -> {
        candle.setControl(new SolidColor(0, endIdx).withColor(green));
        lastApplied = "INTAKE_HAS_PIECE";
      }
      case SHOOTER_READY -> {
        candle.setControl(new SolidColor(0, endIdx).withColor(white));
        lastApplied = "SHOOTER_READY";
      }
      case FAULT -> {
        candle.setControl(new SolidColor(0, endIdx).withColor(red));
        lastApplied = "FAULT";
      }
    }
  }
}