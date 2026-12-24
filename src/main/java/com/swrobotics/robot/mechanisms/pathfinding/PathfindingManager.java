// src/main/java/com/swrobotics/robot/subsystems/pathfinding/PathfindingManager.java
package com.swrobotics.robot.mechanisms.pathfinding;

import com.swrobotics.lib.pathfinding.Obstacle;
import com.swrobotics.lib.pathfinding.PathEnvironment;
import com.swrobotics.lib.pathfinding.pathplanner.SyncPathfinder;
import com.swrobotics.robot.config.RobotConstants.RobotMode;
import com.swrobotics.robot.config.app.ModeResolver;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

import java.util.ArrayList;
import java.util.List;

public class PathfindingManager implements Mechanism {
  private final SyncPathfinder pathfinder;
  private final List<Obstacle> staticObstacles;
  private final List<Obstacle> dynamicObstacles = new ArrayList<>();
  private final double robotAvoidanceRadius;

  private PathEnvironment currentEnvironment = PathEnvironment.EMPTY;
  private int environmentRevision = 0;

  public PathfindingManager(double avoidanceRadius, String fieldJsonName) {
    this.robotAvoidanceRadius = avoidanceRadius;
    this.pathfinder = new SyncPathfinder();

    if (ModeResolver.getMode() == RobotMode.LOG) {
      // In LOG replay, do not initialize native JNI obstacle environments
      this.staticObstacles = new ArrayList<>();
      Scheduler.getDefault().addPeriodic(this::periodic);
      return;
    }

    if (fieldJsonName != null && !fieldJsonName.isEmpty()) {
      this.staticObstacles = Obstacle.loadObstaclesFromJson(fieldJsonName);
    } else {
      this.staticObstacles = new ArrayList<>();
    }

    updateEnvironment();
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public SyncPathfinder getPathfinder() {
    return pathfinder;
  }

  public PathEnvironment getEnvironment() {
    return currentEnvironment;
  }

  public void addDynamicObstacle(Obstacle obstacle) {
    if (obstacle == null || ModeResolver.getMode() == RobotMode.LOG) {
      return;
    }
    dynamicObstacles.add(obstacle);
    updateEnvironment();
  }

  public void clearDynamicObstacles() {
    if (ModeResolver.getMode() == RobotMode.LOG) {
      return;
    }
    dynamicObstacles.clear();
    updateEnvironment();
  }

  private void updateEnvironment() {
    List<Obstacle> allObstacles = new ArrayList<>(staticObstacles.size() + dynamicObstacles.size());
    allObstacles.addAll(staticObstacles);
    allObstacles.addAll(dynamicObstacles);

    currentEnvironment = new PathEnvironment(allObstacles, robotAvoidanceRadius);
    pathfinder.setEnvironment(currentEnvironment);
    environmentRevision++;
  }

  public void periodic() {
    Logger.recordOutput("Pathfinding/StaticObstacleCount", staticObstacles.size());
    Logger.recordOutput("Pathfinding/DynamicObstacleCount", dynamicObstacles.size());
    Logger.recordOutput("Pathfinding/EnvironmentRevision", environmentRevision);
  }
}