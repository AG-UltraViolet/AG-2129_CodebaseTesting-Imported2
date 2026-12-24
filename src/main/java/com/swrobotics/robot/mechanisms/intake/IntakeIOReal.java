package com.swrobotics.robot.mechanisms.intake;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;

public class IntakeIOReal implements IntakeIO {
  private final TalonFX roller = IntakeConfig.kRollerId.createTalonFX();
  private final CANrange canRange = IntakeConfig.kHasCanRange ? IntakeConfig.kCanRangeId.createCANrange() : null;

  private final StatusSignal<AngularVelocity> rollerVel = roller.getVelocity();
  private final StatusSignal<Voltage> rollerVolts = roller.getMotorVoltage();
  private final StatusSignal<Current> rollerCurrent = roller.getStatorCurrent();
  private final StatusSignal<Distance> rangeDist = canRange != null ? canRange.getDistance() : null;

  private final VoltageOut voltReq = new VoltageOut(0);

  public IntakeIOReal() {
    TalonFXConfiguration cfg = new TalonFXConfiguration();
    cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    roller.getConfigurator().apply(cfg);

    BaseStatusSignal.setUpdateFrequencyForAll(50.0, rollerVel, rollerVolts, rollerCurrent);
    if (rangeDist != null) {
      rangeDist.setUpdateFrequency(50.0);
    }
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    BaseStatusSignal.refreshAll(rollerVel, rollerVolts, rollerCurrent);
    inputs.rollerVelocityRpm = rollerVel.getValueAsDouble() * 60.0;
    inputs.rollerAppliedVolts = rollerVolts.getValueAsDouble();
    inputs.rollerStatorCurrentAmps = rollerCurrent.getValueAsDouble();

    if (rangeDist != null) {
      var status = rangeDist.refresh().getStatus();
      inputs.canRangeConnected = status.isOK();
      inputs.canRangeDistanceMeters = status.isOK() ? rangeDist.getValueAsDouble() : Double.POSITIVE_INFINITY;
    } else {
      inputs.canRangeConnected = false;
      inputs.canRangeDistanceMeters = Double.POSITIVE_INFINITY;
    }
  }

  @Override
  public void setRollerVoltage(double volts) {
    roller.setControl(voltReq.withOutput(volts));
  }

  @Override
  public void stop() {
    roller.stopMotor();
  }
}