package com.swrobotics.robot.mechanisms.horizontalSlide;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public class HorizontalSlideIOReal implements HorizontalSlideIO {
  private final TalonFX motor = HorizontalSlideConfig.kMotorId.createTalonFX();

  private final StatusSignal<Angle> position = motor.getPosition();
  private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
  private final StatusSignal<Voltage> appliedVolts = motor.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent();

  private final PositionVoltage posReq = new PositionVoltage(0).withSlot(0);
  private final VoltageOut voltReq = new VoltageOut(0);

  public HorizontalSlideIOReal() {
    TalonFXConfiguration cfg = new TalonFXConfiguration();
    cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    cfg.Slot0.kP = HorizontalSlideConfig.kP;
    cfg.Slot0.kI = HorizontalSlideConfig.kI;
    cfg.Slot0.kD = HorizontalSlideConfig.kD;
    cfg.Slot0.kV = HorizontalSlideConfig.kV;
    cfg.Slot0.kG = 0.0; // No vertical gravity on horizontal slide
    cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    cfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold = metersToRotations(HorizontalSlideConfig.kMaxExtensionMeters);
    cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    cfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold = metersToRotations(HorizontalSlideConfig.kMinExtensionMeters);
    motor.getConfigurator().apply(cfg);

    BaseStatusSignal.setUpdateFrequencyForAll(50.0, position, velocity, appliedVolts, statorCurrent);
  }

  private double rotationsToMeters(double rot) {
    return (rot / HorizontalSlideConfig.kGearRatio) * (2.0 * Math.PI * HorizontalSlideConfig.kPinionRadiusMeters);
  }

  private double metersToRotations(double meters) {
    return (meters / (2.0 * Math.PI * HorizontalSlideConfig.kPinionRadiusMeters)) * HorizontalSlideConfig.kGearRatio;
  }

  @Override
  public void updateInputs(HorizontalSlideIOInputs inputs) {
    BaseStatusSignal.refreshAll(position, velocity, appliedVolts, statorCurrent);
    inputs.positionMeters = rotationsToMeters(position.getValueAsDouble());
    inputs.velocityMetersPerSec = rotationsToMeters(velocity.getValueAsDouble());
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
  }

  @Override
  public void setPosition(double meters) {
    double clamped = Math.clamp(meters, HorizontalSlideConfig.kMinExtensionMeters,
        HorizontalSlideConfig.kMaxExtensionMeters);
    motor.setControl(posReq.withPosition(metersToRotations(clamped)));
  }

  @Override
  public void setVoltage(double volts) {
    motor.setControl(voltReq.withOutput(volts));
  }

  @Override
  public void zeroEncoder() {
    motor.setPosition(0.0);
  }

  @Override
  public void stop() {
    motor.stopMotor();
  }
}