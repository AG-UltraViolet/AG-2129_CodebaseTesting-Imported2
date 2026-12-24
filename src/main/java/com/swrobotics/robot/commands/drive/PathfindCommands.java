// src/main/java/com/swrobotics/robot/commands/PathfindCommands.java
package com.swrobotics.robot.commands.drive;

import com.pathplanner.lib.path.PathConstraints;
import com.swrobotics.lib.pathfinding.pathplanner.AutoBuilderExt;
import com.swrobotics.robot.RobotContainer;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.command3.Command;

public final class PathfindCommands {
  // Tune max velocity (m/s), accel (m/s^2), angular vel (rad/s), angular accel
  // (rad/s^2)
  public static final PathConstraints kDefaultConstraints = new PathConstraints(3.0, 2.0, Math.PI, Math.PI);

  private PathfindCommands() {
  }

  /**
   * Pathfinds from the robot's current pose to targetPose using the Rust JNI
   * obstacle map.
   */
  public static Command goToPose(RobotContainer robot, Pose2d targetPose) {
    return AutoBuilderExt.pathfindToPose(
        robot.getPathfindingEnvironment(),
        targetPose,
        kDefaultConstraints)
        .withName("Pathfind_" + String.format("%.1f_%.1f", targetPose.getX(), targetPose.getY()));
  }

  /** Convenience overload using degrees for heading. */
  public static Command goToPose(RobotContainer robot, double xMeters, double yMeters, double headingDeg) {
    return goToPose(robot, new Pose2d(xMeters, yMeters, Rotation2d.fromDegrees(headingDeg)));
  }
}