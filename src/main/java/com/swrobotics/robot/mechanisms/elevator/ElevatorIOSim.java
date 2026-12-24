// src/main/java/com/swrobotics/robot/subsystems/elevator/ElevatorIOSim.java
package com.swrobotics.robot.mechanisms.elevator;

import com.swrobotics.robot.config.RobotConstants;

import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.simulation.ElevatorSim;

public class ElevatorIOSim implements ElevatorIO {
  private final ElevatorSim sim = new ElevatorSim(
      DCMotor.getKrakenX60Foc(2),
      ElevatorConfig.kGearRatio,
      ElevatorConfig.kCarriageMassKg,
      ElevatorConfig.kSpoolRadiusMeters,
      ElevatorConfig.kMinHeightMeters,
      ElevatorConfig.kMaxHeightMeters,
      true,
      ElevatorConfig.kMinHeightMeters);

  private final ProfiledPIDController controller = new ProfiledPIDController(
      180.0,
      0.0,
      18.0,
      new TrapezoidProfile.Constraints(1.8, 5.0));

  private boolean closedLoop = false;
  private boolean homed = false;
  private double targetMeters = ElevatorConfig.kMinHeightMeters;
  private double appliedVolts = 0.0;

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    if (closedLoop && homed) {
      double pidOut = controller.calculate(sim.getPosition(), targetMeters);
      double ffVolts = 1.15;
      appliedVolts = Math.clamp(pidOut + ffVolts, -12.0, 12.0);
    }

    sim.setInputVoltage(appliedVolts);
    sim.update(RobotConstants.kLoopPeriodSeconds);

    inputs.leaderConnected = true;
    inputs.followerConnected = true;
    inputs.homed = homed;
    inputs.positionMeters = sim.getPosition();
    inputs.velocityMetersPerSec = sim.getVelocity();
    inputs.appliedVolts = appliedVolts;
    inputs.supplyCurrentAmps = 0.0; // Todo: calculate current draw
    inputs.statorCurrentAmps = 0.0;
    inputs.tempCelsius = 28.0;
  }

  @Override
  public void setMotionMagicPosition(double meters) {
    if (!homed)
      return;
    closedLoop = true;
    targetMeters = Math.clamp(meters, ElevatorConfig.kMinHeightMeters, ElevatorConfig.kMaxHeightMeters);
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVolts = Math.clamp(volts, -12.0, 12.0);
  }

  @Override
  public void zeroAtBottom() {
    homed = true;
    controller.reset(0.0);
  }

  @Override
  public void stop() {
    setVoltage(0.0);
  }
}