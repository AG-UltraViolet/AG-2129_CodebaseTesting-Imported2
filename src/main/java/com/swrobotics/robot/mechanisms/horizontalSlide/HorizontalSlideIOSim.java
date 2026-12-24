// src/main/java/com/swrobotics/robot/subsystems/intakeArm/HorizontalSlideIOSim.java
package com.swrobotics.robot.mechanisms.horizontalSlide;

import com.swrobotics.robot.config.RobotConstants;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;

public class HorizontalSlideIOSim implements HorizontalSlideIO {
  // simulateGravity = false accurately models a horizontal linear carriage
  private final ElevatorSim sim = new ElevatorSim(
      DCMotor.getKrakenX60Foc(1),
      HorizontalSlideConfig.kGearRatio,
      HorizontalSlideConfig.kCarriageMassKg,
      HorizontalSlideConfig.kPinionRadiusMeters,
      HorizontalSlideConfig.kMinExtensionMeters,
      HorizontalSlideConfig.kMaxExtensionMeters,
      false,
      0.0);

  private final PIDController pid = new PIDController(HorizontalSlideConfig.kP, HorizontalSlideConfig.kI,
      HorizontalSlideConfig.kD);
  private boolean closedLoop = true;
  private double targetMeters = 0.0;
  private double appliedVolts = 0.0;

  @Override
  public void updateInputs(HorizontalSlideIOInputs inputs) {
    if (closedLoop) {
      appliedVolts = Math.clamp(pid.calculate(sim.getPosition(), targetMeters), -12.0, 12.0);
    }
    sim.setInputVoltage(appliedVolts);
    sim.update(RobotConstants.kLoopPeriodSeconds);

    inputs.positionMeters = sim.getPosition();
    inputs.velocityMetersPerSec = sim.getVelocity();
    inputs.appliedVolts = appliedVolts;
    inputs.statorCurrentAmps = Math.abs(appliedVolts) > 1.0 ? 25.0 : 1.0; // TODO: calculate current draw
  }

  @Override
  public void setPosition(double meters) {
    closedLoop = true;
    targetMeters = Math.clamp(
        meters, HorizontalSlideConfig.kMinExtensionMeters, HorizontalSlideConfig.kMaxExtensionMeters);
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVolts = Math.clamp(volts, -12.0, 12.0);
  }

  @Override
  public void stop() {
    setVoltage(0.0);
  }
}