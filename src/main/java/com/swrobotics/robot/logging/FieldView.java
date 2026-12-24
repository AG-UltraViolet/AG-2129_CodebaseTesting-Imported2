// src/main/java/com/swrobotics/robot/logging/FieldView.java
package com.swrobotics.robot.logging;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.smartdashboard.FieldObject2d;
import org.wpilib.telemetry.Telemetry;

import java.util.List;

/**
 * 2D field view published via WPILib Telemetry and AdvantageKit for SimGUI and
 * AdvantageScope.
 */
public final class FieldView {
  private static final Field2d field = new Field2d();

  public static final FieldObject2d robotPose = field.getRobotObject();
  public static final FieldObject2d visionEstimates = field.getObject("Vision estimates");
  public static final FieldObject2d pathPlannerPath = field.getObject("PathPlanner path");
  public static final FieldObject2d pathPlannerSetpoint = field.getObject("PathPlanner setpoint");
  public static final FieldObject2d targetPose = field.getObject("Scoring target");

  private FieldView() {
  }

  public static void publish() {
    Telemetry.log("FieldView", field);
  }

  public static void setRobotPose(Pose2d pose) {
    robotPose.setPose(pose);
    Logger.recordOutput("FieldView/RobotPose", pose);
    publish();
  }

  public static void setPathPlannerPath(List<Pose2d> poses) {
    pathPlannerPath.setPoses(poses);
    Logger.recordOutput("FieldView/PathPlannerPath", poses.toArray(new Pose2d[0]));
    publish();
  }

  public static void setPathPlannerSetpoint(Pose2d setpoint) {
    pathPlannerSetpoint.setPose(setpoint);
    Logger.recordOutput("FieldView/PathPlannerSetpoint", setpoint);
    publish();
  }
}