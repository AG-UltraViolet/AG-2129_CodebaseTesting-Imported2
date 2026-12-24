package com.swrobotics.robot.mechanisms.shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public class ShooterIOReal implements ShooterIO {
  private final TalonFX topFlywheel = ShooterConfig.kTopFlywheelId.createTalonFX();
  private final TalonFX bottomFlywheel = ShooterConfig.kBottomFlywheelId.createTalonFX();
  private final TalonFX hood = ShooterConfig.kHoodId.createTalonFX();

  private final StatusSignal<AngularVelocity> topVel;
  private final StatusSignal<AngularVelocity> bottomVel;
  private final StatusSignal<Voltage> topVolts;
  private final StatusSignal<Voltage> bottomVolts;
  private final StatusSignal<Current> topCurrent;
  private final StatusSignal<Current> bottomCurrent;

  private final StatusSignal<Angle> hoodPos;
  private final StatusSignal<AngularVelocity> hoodVel;
  private final StatusSignal<Voltage> hoodVolts;
  private final StatusSignal<Current> hoodCurrent;

  private final VelocityVoltage velocityReq = new VelocityVoltage(0).withSlot(0);
  private final PositionVoltage hoodReq = new PositionVoltage(0).withSlot(0);
  private boolean hoodHomed = true;

  public ShooterIOReal() {
    TalonFXConfiguration fwConfig = new TalonFXConfiguration();
    fwConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    fwConfig.Slot0.kP = ShooterConfig.kFlywheelP;
    fwConfig.Slot0.kI = ShooterConfig.kFlywheelI;
    fwConfig.Slot0.kD = ShooterConfig.kFlywheelD;
    fwConfig.Slot0.kV = ShooterConfig.kFlywheelV;
    topFlywheel.getConfigurator().apply(fwConfig);
    bottomFlywheel.getConfigurator().apply(fwConfig);

    TalonFXConfiguration hoodConfig = new TalonFXConfiguration();
    hoodConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    hoodConfig.Slot0.kP = ShooterConfig.kHoodP;
    hoodConfig.Slot0.kI = ShooterConfig.kHoodI;
    hoodConfig.Slot0.kD = ShooterConfig.kHoodD;
    hoodConfig.Slot0.kG = ShooterConfig.kHoodG;
    hoodConfig.Slot0.GravityType = GravityTypeValue.Arm_Cosine; //
    hoodConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    hoodConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = radsToHoodRotations(ShooterConfig.kHoodMaxAngleRads);
    hoodConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    hoodConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = radsToHoodRotations(ShooterConfig.kHoodMinAngleRads);
    hood.getConfigurator().apply(hoodConfig);
    hood.setPosition(radsToHoodRotations(ShooterConfig.kHoodMinAngleRads));

    topVel = topFlywheel.getVelocity();
    bottomVel = bottomFlywheel.getVelocity();
    topVolts = topFlywheel.getMotorVoltage();
    bottomVolts = bottomFlywheel.getMotorVoltage();
    topCurrent = topFlywheel.getStatorCurrent();
    bottomCurrent = bottomFlywheel.getStatorCurrent();

    hoodPos = hood.getPosition();
    hoodVel = hood.getVelocity();
    hoodVolts = hood.getMotorVoltage();
    hoodCurrent = hood.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, topVel, bottomVel, topVolts, bottomVolts, topCurrent, bottomCurrent,
        hoodPos, hoodVel, hoodVolts, hoodCurrent);
  }

  private double hoodRotationsToRads(double rotations) {
    return (rotations / ShooterConfig.kHoodGearRatio) * 2.0 * Math.PI;
  }

  private double radsToHoodRotations(double rads) {
    return (rads / (2.0 * Math.PI)) * ShooterConfig.kHoodGearRatio;
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        topVel, bottomVel, topVolts, bottomVolts, topCurrent, bottomCurrent,
        hoodPos, hoodVel, hoodVolts, hoodCurrent);

    inputs.topVelocityRpm = (topVel.getValueAsDouble() / ShooterConfig.kFlywheelGearRatio) * 60.0;
    inputs.bottomVelocityRpm = (bottomVel.getValueAsDouble() / ShooterConfig.kFlywheelGearRatio) * 60.0;
    inputs.topAppliedVolts = topVolts.getValueAsDouble();
    inputs.bottomAppliedVolts = bottomVolts.getValueAsDouble();
    inputs.topStatorCurrentAmps = topCurrent.getValueAsDouble();
    inputs.bottomStatorCurrentAmps = bottomCurrent.getValueAsDouble();

    inputs.hoodAngleRads = hoodRotationsToRads(hoodPos.getValueAsDouble());
    inputs.hoodVelocityRadsPerSec = hoodRotationsToRads(hoodVel.getValueAsDouble());
    inputs.hoodAppliedVolts = hoodVolts.getValueAsDouble();
    inputs.hoodStatorCurrentAmps = hoodCurrent.getValueAsDouble();
    inputs.hoodHomed = hoodHomed;
  }

  @Override
  public void setFlywheelVelocity(double topRpm, double bottomRpm) {
    topFlywheel.setControl(velocityReq.withVelocity((topRpm / 60.0) * ShooterConfig.kFlywheelGearRatio));
    bottomFlywheel.setControl(velocityReq.withVelocity((bottomRpm / 60.0) * ShooterConfig.kFlywheelGearRatio));
  }

  @Override
  public void setHoodAngle(double rads) {
    double clamped = Math.clamp(rads, ShooterConfig.kHoodMinAngleRads, ShooterConfig.kHoodMaxAngleRads);
    hood.setControl(hoodReq.withPosition(radsToHoodRotations(clamped)));
  }

  @Override
  public void resetHoodPosition(double rads) {
    hood.setPosition(radsToHoodRotations(rads));
    hoodHomed = true;
  }

  @Override
  public void stop() {
    topFlywheel.stopMotor();
    bottomFlywheel.stopMotor();
    hood.stopMotor();
  }
}