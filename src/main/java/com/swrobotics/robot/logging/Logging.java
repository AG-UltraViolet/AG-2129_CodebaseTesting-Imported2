package com.swrobotics.robot.logging;

import com.swrobotics.robot.config.RobotConstants;
import com.swrobotics.robot.config.RobotConstants.RobotMode;
import com.swrobotics.robot.config.app.ModeResolver;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

public final class Logging {
  private Logging() {
  }

  public static void initialize() {
    RobotMode mode = ModeResolver.getMode();

    Logger.recordMetadata("ProjectName", "FRC-2129-2027-Biocore");
    Logger.recordMetadata("Season", "2027");
    Logger.recordMetadata("OperatingMode", mode.name());
    Logger.recordMetadata("TuningAllowed", Boolean.toString(RobotConstants.kTuningAllowed));

    switch (mode) {
      case REAL:
        Logger.addDataReceiver(new WPILOGWriter("/media/sda1/"));
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case SIM:
        Logger.addDataReceiver(new WPILOGWriter("logs/"));
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case LOG:
        String sourcePath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(sourcePath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(sourcePath, "_replay")));
        Logger.addDataReceiver(new NT4Publisher());
        break;
    }

    Logger.start();
  }
}