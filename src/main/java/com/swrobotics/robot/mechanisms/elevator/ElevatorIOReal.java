// src/main/java/com/swrobotics/robot/subsystems/elevator/ElevatorIOReal.java
package com.swrobotics.robot.mechanisms.elevator;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.swrobotics.lib.ctre.NTMotionMagicConfigs;
import com.swrobotics.lib.ctre.TalonFXConfigHelper;
import com.swrobotics.robot.config.RobotConstants;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

public class ElevatorIOReal implements ElevatorIO {
  private final TalonFX leader = ElevatorConfig.kLeaderId.createTalonFX();
  private final TalonFX follower = ElevatorConfig.kFollowerId.createTalonFX();

  private final StatusSignal<Angle> posSignal = leader.getPosition();
  private final StatusSignal<AngularVelocity> velSignal = leader.getVelocity();
  private final StatusSignal<Voltage> voltsSignal = leader.getMotorVoltage();
  private final StatusSignal<Current> supplySignal = leader.getSupplyCurrent();
  private final StatusSignal<Current> statorSignal = leader.getStatorCurrent();
  private final StatusSignal<Temperature> tempSignal = leader.getDeviceTemp();

  private final MotionMagicTorqueCurrentFOC mmReq = new MotionMagicTorqueCurrentFOC(0).withSlot(0);
  private final VoltageOut voltReq = new VoltageOut(0);

  private boolean homed = false;

  public ElevatorIOReal() {
    TalonFXConfigHelper cfg = new TalonFXConfigHelper();
    cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    cfg.CurrentLimits.SupplyCurrentLimit = ElevatorConfig.kSupplyCurrentLimitAmps;
    cfg.CurrentLimits.StatorCurrentLimitEnable = true;
    cfg.CurrentLimits.StatorCurrentLimit = ElevatorConfig.kStatorCurrentLimitAmps;

    cfg.Slot0.GravityType = GravityTypeValue.Elevator_Static;
    cfg.Slot0.kS = ElevatorConfig.kS;
    cfg.Slot0.kV = ElevatorConfig.kV;
    cfg.Slot0.kA = ElevatorConfig.kA;
    cfg.Slot0.kG = ElevatorConfig.kG;
    cfg.Slot0.kP = ElevatorConfig.kP;
    cfg.Slot0.kI = ElevatorConfig.kI;
    cfg.Slot0.kD = ElevatorConfig.kD;

    cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    cfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold = metersToRotations(ElevatorConfig.kMaxHeightMeters);
    cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    cfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold = metersToRotations(ElevatorConfig.kMinHeightMeters);

    if (RobotConstants.kTuningAllowed) {
      cfg.addTunable(new NTMotionMagicConfigs(
          "Elevator/MotionMagic",
          ElevatorConfig.kCruiseVelocityRotPerSec,
          ElevatorConfig.kAccelerationRotPerSec2,
          ElevatorConfig.kJerkRotPerSec3));
    } else {
      cfg.MotionMagic.MotionMagicCruiseVelocity = ElevatorConfig.kCruiseVelocityRotPerSec;
      cfg.MotionMagic.MotionMagicAcceleration = ElevatorConfig.kAccelerationRotPerSec2;
      cfg.MotionMagic.MotionMagicJerk = ElevatorConfig.kJerkRotPerSec3;
    }

    cfg.apply(leader);

    TalonFXConfiguration followerCfg = new TalonFXConfiguration();
    followerCfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    follower.getConfigurator().apply(followerCfg);

    MotorAlignmentValue alignment = ElevatorConfig.kFollowerOpposed
        ? MotorAlignmentValue.Opposed
        : MotorAlignmentValue.Aligned;
    follower.setControl(new Follower(ElevatorConfig.kLeaderId.id(), alignment));

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, posSignal, velSignal, voltsSignal, supplySignal, statorSignal, tempSignal);
  }

  private double rotationsToMeters(double rot) {
    return (rot / ElevatorConfig.kGearRatio) * (2.0 * Math.PI * ElevatorConfig.kSpoolRadiusMeters);
  }

  private double metersToRotations(double meters) {
    return (meters / (2.0 * Math.PI * ElevatorConfig.kSpoolRadiusMeters)) * ElevatorConfig.kGearRatio;
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    var status = BaseStatusSignal.refreshAll(
        posSignal, velSignal, voltsSignal, supplySignal, statorSignal, tempSignal);
    inputs.leaderConnected = status.isOK();
    inputs.followerConnected = follower.isConnected();
    inputs.homed = homed;
    inputs.positionMeters = rotationsToMeters(posSignal.getValueAsDouble());
    inputs.velocityMetersPerSec = rotationsToMeters(velSignal.getValueAsDouble());
    inputs.appliedVolts = voltsSignal.getValueAsDouble();
    inputs.supplyCurrentAmps = supplySignal.getValueAsDouble();
    inputs.statorCurrentAmps = statorSignal.getValueAsDouble();
    inputs.tempCelsius = tempSignal.getValueAsDouble();
  }

  @Override
  public void setMotionMagicPosition(double meters) {
    double clamped = Math.clamp(meters, ElevatorConfig.kMinHeightMeters, ElevatorConfig.kMaxHeightMeters);
    leader.setControl(mmReq.withPosition(metersToRotations(clamped)));
  }

  @Override
  public void setVoltage(double volts) {
    leader.setControl(voltReq.withOutput(volts));
  }

  @Override
  public void zeroAtBottom() {
    leader.setPosition(0.0);
    homed = true;
  }

  @Override
  public void stop() {
    leader.stopMotor();
  }
}