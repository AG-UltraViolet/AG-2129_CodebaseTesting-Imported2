package com.swrobotics.robot.mechanisms.drive;

import com.swrobotics.robot.config.RobotConstants;

public final class SimSwerveIO extends CtreSwerveIO {
  @Override
  public void updateInputs(Inputs inputs) {
    getDrivetrain().updateSimState(RobotConstants.kLoopPeriodSeconds, 12.0);
    super.updateInputs(inputs);
  }
}
