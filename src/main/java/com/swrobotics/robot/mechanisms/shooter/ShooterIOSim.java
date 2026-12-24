package com.swrobotics.robot.mechanisms.shooter;

import com.swrobotics.robot.config.RobotConstants;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.SingleJointedArmSim;

public class ShooterIOSim implements ShooterIO {
  private static final double RAD_PER_SEC_TO_RPM = 60.0 / (2.0 * Math.PI);
  private static final DCMotor KRAKEN_X60 = DCMotor.getKrakenX60Foc(1);

  private final FlywheelSim topSim = new FlywheelSim(
      Models.angularVelocityFromPhysicalConstants(
          KRAKEN_X60, ShooterConfig.kFlywheelMOI, ShooterConfig.kFlywheelGearRatio),
      KRAKEN_X60);
  private final FlywheelSim bottomSim = new FlywheelSim(
      Models.angularVelocityFromPhysicalConstants(
          KRAKEN_X60, ShooterConfig.kFlywheelMOI, ShooterConfig.kFlywheelGearRatio),
      KRAKEN_X60);

  private final SingleJointedArmSim hoodSim = new SingleJointedArmSim(
      KRAKEN_X60,
      ShooterConfig.kHoodGearRatio,
      ShooterConfig.kHoodMOI,
      ShooterConfig.kHoodLengthMeters,
      ShooterConfig.kHoodMinAngleRads,
      ShooterConfig.kHoodMaxAngleRads,
      true,
      ShooterConfig.kHoodMinAngleRads);

  private final PIDController topPid = new PIDController(ShooterConfig.kFlywheelP, 0, 0);
  private final PIDController bottomPid = new PIDController(ShooterConfig.kFlywheelP, 0, 0);
  private final SimpleMotorFeedforward fwFf = new SimpleMotorFeedforward(0, ShooterConfig.kFlywheelV / 60.0);

  private final PIDController hoodPid = new PIDController(ShooterConfig.kHoodP, ShooterConfig.kHoodI,
      ShooterConfig.kHoodD);

  private double targetTopRpm = 0.0;
  private double targetBottomRpm = 0.0;
  private double targetHoodRads = ShooterConfig.kHoodMinAngleRads;
  private boolean flywheelsActive = false;

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    double currentTopRpm = topSim.getAngularVelocity() * RAD_PER_SEC_TO_RPM;
    double currentBottomRpm = bottomSim.getAngularVelocity() * RAD_PER_SEC_TO_RPM;

    double topVolts = flywheelsActive
        ? Math.clamp(topPid.calculate(currentTopRpm, targetTopRpm) + fwFf.calculate(targetTopRpm), -12.0, 12.0)
        : 0.0;
    double bottomVolts = flywheelsActive
        ? Math.clamp(
            bottomPid.calculate(currentBottomRpm, targetBottomRpm) + fwFf.calculate(targetBottomRpm),
            -12.0, 12.0)
        : 0.0;

    double hoodAngleRads = hoodSim.getAngle();
    double hoodVolts = Math.clamp(
        hoodPid.calculate(hoodAngleRads, targetHoodRads) + ShooterConfig.kHoodG * Math.cos(hoodAngleRads),
        -12.0, 12.0);

    topSim.setInputVoltage(topVolts);
    bottomSim.setInputVoltage(bottomVolts);
    hoodSim.setInputVoltage(hoodVolts);

    topSim.update(RobotConstants.kLoopPeriodSeconds);
    bottomSim.update(RobotConstants.kLoopPeriodSeconds);
    hoodSim.update(RobotConstants.kLoopPeriodSeconds);

    double topOmega = topSim.getAngularVelocity();
    double bottomOmega = bottomSim.getAngularVelocity();
    double hoodOmega = hoodSim.getVelocity();

    inputs.topVelocityRpm = topOmega * RAD_PER_SEC_TO_RPM;
    inputs.bottomVelocityRpm = bottomOmega * RAD_PER_SEC_TO_RPM;
    inputs.topAppliedVolts = topVolts;
    inputs.bottomAppliedVolts = bottomVolts;
    inputs.topStatorCurrentAmps = estimateMotorCurrent(topOmega * ShooterConfig.kFlywheelGearRatio, topVolts);
    inputs.bottomStatorCurrentAmps = estimateMotorCurrent(bottomOmega * ShooterConfig.kFlywheelGearRatio, bottomVolts);

    inputs.hoodAngleRads = hoodAngleRads;
    inputs.hoodVelocityRadsPerSec = hoodOmega;
    inputs.hoodAppliedVolts = hoodVolts;
    inputs.hoodStatorCurrentAmps = estimateMotorCurrent(hoodOmega * ShooterConfig.kHoodGearRatio, hoodVolts);
    inputs.hoodHomed = true;
  }

  private static double estimateMotorCurrent(double rotorOmegaRadPerSec, double volts) {
    if (Math.abs(volts) < 1e-6) {
      return 0.0;
    }
    return Math.abs(KRAKEN_X60.getCurrent(rotorOmegaRadPerSec, volts));
  }

  @Override
  public void setFlywheelVelocity(double topRpm, double bottomRpm) {
    this.flywheelsActive = true;
    this.targetTopRpm = topRpm;
    this.targetBottomRpm = bottomRpm;
  }

  @Override
  public void setHoodAngle(double rads) {
    this.targetHoodRads = Math.clamp(rads, ShooterConfig.kHoodMinAngleRads, ShooterConfig.kHoodMaxAngleRads);
  }

  @Override
  public void stop() {
    this.flywheelsActive = false;
    this.targetTopRpm = 0.0;
    this.targetBottomRpm = 0.0;
  }
}