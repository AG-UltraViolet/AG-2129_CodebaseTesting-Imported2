// src/main/java/com/swrobotics/lib/pathfinding/pathplanner/PathfindingCommandExt.java
package com.swrobotics.lib.pathfinding.pathplanner;

// BLOCKED until a WPILib 2027-compatible PathPlannerLib vendordep is installed:
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PathFollowingController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.PPLibTelemetry;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.swrobotics.lib.pathfinding.PathEnvironment;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;

import java.util.Arrays;
import java.util.List;
import java.util.function.BiConsumer;
import java.util.function.IntConsumer;
import java.util.function.Supplier;

/** Commands v3 factory for real-time obstacle-avoiding pathfinding. */
public final class PathfindingCommandExt {
  private PathfindingCommandExt() {
  }

  public static Command create(
      PathEnvironment environment,
      List<Pose2d> targetPoses,
      PathConstraints constraints,
      double goalEndVel,
      IntConsumer selectedGoalConsumer,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisVelocities> speedsSupplier,
      BiConsumer<ChassisVelocities, DriveFeedforwards> output,
      PathFollowingController controller,
      RobotConfig robotConfig,
      Mechanism... requirements) {

    final Timer timer = new Timer();

    // Check autocomplete on Command.requiring(...): confirm whether the next stage
    // method is .executing(coroutine -> ...) or .run(coroutine -> ...) in your beta
    // JAR.
    return Command.requiring(Arrays.asList(requirements))
        .executing(coroutine -> {
          PathPlannerTrajectory currentTrajectory = null;
          double timeOffset = 0.0;
          boolean finish = false;

          try {
            Pose2d startPose = poseSupplier.get();
            controller.reset(startPose, speedsSupplier.get());

            for (Pose2d targetPose : targetPoses) {
              if (startPose.getTranslation().getDistance(targetPose.getTranslation()) < 0.5) {
                output.accept(
                    new ChassisVelocities(),
                    DriveFeedforwards.zeros(robotConfig.numModules));
                finish = true;
                break;
              }
            }

            if (!finish) {
              PathfinderExt pathfinder = AutoBuilderExt.getPathfinder();
              pathfinder.setEnvironment(environment);
              pathfinder.setStartPosition(startPose.getTranslation());
              pathfinder.setGoalPoses(targetPoses);

              while (currentTrajectory == null
                  || !timer.hasElapsed(currentTrajectory.getTotalTimeSeconds() - timeOffset)) {
                Pose2d currentPose = poseSupplier.get();
                ChassisVelocities currentSpeeds = speedsSupplier.get();

                PathPlannerLogging.logCurrentPose(currentPose);
                PPLibTelemetry.setCurrentPose(currentPose);

                // Skip replanning once close to the end of the active trajectory
                boolean skipUpdates = currentTrajectory != null
                    && currentPose.getTranslation().getDistance(
                        currentTrajectory.getEndState().pose.getTranslation()) < 2.0;

                if (!skipUpdates && pathfinder.isNewPathAvailable()) {
                  PathfinderExt.Path pathInfo = pathfinder.getCurrentPath(constraints, goalEndVel);
                  PathPlannerPath currentPath = pathInfo.path();

                  if (selectedGoalConsumer != null) {
                    selectedGoalConsumer.accept(pathInfo.goalIndex());
                  }

                  if (currentPath != null) {
                    currentTrajectory = new PathPlannerTrajectory(
                        currentPath,
                        currentSpeeds,
                        currentPose.getRotation(),
                        robotConfig);

                    var states = currentTrajectory.getStates();
                    if (states.size() >= 2) {
                      int idx1 = 0;
                      int idx2 = 1;
                      while (idx2 < states.size() - 1) {
                        double dist2 = currentTrajectory.getState(idx2).pose
                            .getTranslation()
                            .getDistance(currentPose.getTranslation());
                        double distNext = currentTrajectory.getState(idx2 + 1).pose
                            .getTranslation()
                            .getDistance(currentPose.getTranslation());
                        if (distNext < dist2) {
                          idx1++;
                          idx2++;
                        } else {
                          break;
                        }
                      }

                      var state1 = currentTrajectory.getState(idx1);
                      var state2 = currentTrajectory.getState(idx2);
                      double d = state1.pose.getTranslation()
                          .getDistance(state2.pose.getTranslation());
                      double t = (d > 1e-6)
                          ? currentPose.getTranslation()
                              .getDistance(state1.pose.getTranslation()) / d
                          : 0.0;
                      t = Math.clamp(t, 0.0, 1.0);

                      timeOffset = MathUtil.lerp(state1.timeSeconds, state2.timeSeconds, t);
                    } else {
                      timeOffset = 0.0;
                    }

                    if (timeOffset <= 0.02
                        && Math.hypot(currentSpeeds.vx, currentSpeeds.vy) < 0.1) {
                      timeOffset = 0.02;
                    }

                    PathPlannerLogging.logActivePath(currentPath);
                    PPLibTelemetry.setCurrentPath(currentPath);

                    timer.reset();
                    timer.start();
                  }
                }

                if (currentTrajectory != null) {
                  var targetState = currentTrajectory.sample(timer.get() + timeOffset);
                  ChassisVelocities targetSpeeds = controller.calculateRobotRelativeSpeeds(currentPose, targetState);

                  double currentVel = Math.hypot(currentSpeeds.vx, currentSpeeds.vy);
                  PPLibTelemetry.setTargetPose(targetState.pose);
                  PathPlannerLogging.logTargetPose(targetState.pose);
                  PPLibTelemetry.setVelocities(
                      currentVel,
                      targetState.linearVelocity,
                      currentSpeeds.omega,
                      targetSpeeds.omega);

                  output.accept(targetSpeeds, targetState.feedforwards);
                }

                coroutine.yield();
              }

              // Normal completion only (not reached if canceled mid-path)
              if (goalEndVel < 0.1) {
                output.accept(
                    new ChassisVelocities(),
                    DriveFeedforwards.zeros(robotConfig.numModules));
              }
            }
          } finally {
            timer.stop();
            PathPlannerLogging.logActivePath(null);
          }
        })
        .named("PathfindingCommandExt");
  }
}