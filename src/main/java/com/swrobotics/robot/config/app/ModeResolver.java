package com.swrobotics.robot.config.app;

import org.wpilib.framework.RobotBase;

import com.swrobotics.robot.config.RobotConstants;
import com.swrobotics.robot.config.RobotConstants.RobotMode;

public final class ModeResolver {
  private ModeResolver() {
  }

  public static RobotConstants.RobotMode getMode() {
    if (RobotBase.isReal()) {
      return RobotConstants.RobotMode.REAL;
    }
    if (RobotConstants.kCurrentMode == RobotConstants.RobotMode.REAL) {
      return RobotConstants.RobotMode.SIM;
    }
    return RobotConstants.kCurrentMode;
  }
}