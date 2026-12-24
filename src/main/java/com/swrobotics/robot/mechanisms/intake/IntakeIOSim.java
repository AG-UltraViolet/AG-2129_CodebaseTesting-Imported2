package com.swrobotics.robot.mechanisms.intake;

import com.swrobotics.robot.config.RobotConstants;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;

public class IntakeIOSim implements IntakeIO {
  private static final double RAD_PER_SEC_TO_RPM = 60.0 / (2.0 * Math.PI);
  private static final DCMotor ROLLER_MOTOR = DCMotor.getKrakenX60Foc(1);

  private final FlywheelSim rollerSim = new FlywheelSim(
      Models.angularVelocityFromPhysicalConstants(ROLLER_MOTOR, 0.002, 2.0),
      ROLLER_MOTOR);

  private double appliedVolts = 0.0;
  private boolean simulatedGamePiecePresent = false;

  public void setSimulatedGamePiecePresent(boolean present) {
    this.simulatedGamePiecePresent = present;
  }

  @Override // f
  public void updateInputs(IntakeIOInputs inputs) {
    rollerSim.setInputVoltage(appliedVolts);
    rollerSim.update(RobotConstants.kLoopPeriodSeconds);

    double omegaRadPerSec = rollerSim.getAngularVelocity();
    double estimatedCurrentAmps = Math.abs(appliedVolts) < 1e-6
        ? 0.0
        : Math.abs(ROLLER_MOTOR.getCurrent(omegaRadPerSec, appliedVolts));

    inputs.rollerVelocityRpm = omegaRadPerSec * RAD_PER_SEC_TO_RPM;
    inputs.rollerAppliedVolts = appliedVolts;
    inputs.rollerStatorCurrentAmps = simulatedGamePiecePresent && Math.abs(appliedVolts) > 1.0
        ? 25.0
        : estimatedCurrentAmps;

    inputs.canRangeConnected = IntakeConfig.kHasCanRange;
    inputs.canRangeDistanceMeters = simulatedGamePiecePresent ? 0.05 : 1.50;
  }

  @Override
  public void setRollerVoltage(double volts) {
    appliedVolts = Math.clamp(volts, -12.0, 12.0);
  }

  @Override
  public void stop() {
    appliedVolts = 0.0;
  }
}