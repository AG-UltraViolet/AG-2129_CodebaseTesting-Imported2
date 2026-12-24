// src/main/java/com/swrobotics/lib/pathfinding/pathplanner/AutoBuilderExt.java
package com.swrobotics.lib.pathfinding.pathplanner;

// BLOCKED until a WPILib 2027-compatible PathPlannerLib vendordep is installed:
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PathFollowingController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.FlippingUtil;
import com.swrobotics.lib.pathfinding.PathEnvironment;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.BiConsumer;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.IntConsumer;
import java.util.function.Supplier;

public final class AutoBuilderExt {
  private static PathfinderExt pathfinder;

  private static Supplier<Pose2d> poseSupplier;
  private static Supplier<ChassisVelocities> robotRelativeSpeedsSupplier;
  private static BiConsumer<ChassisVelocities, DriveFeedforwards> output;
  private static PathFollowingController controller;
  private static RobotConfig robotConfig;
  private static Mechanism[] driveRequirements;

  public static void configure(
      Supplier<Pose2d> poseSupplier,
      Consumer<Pose2d> resetPose,
      Supplier<ChassisVelocities> robotRelativeSpeedsSupplier,
      BiConsumer<ChassisVelocities, DriveFeedforwards> output,
      PathFollowingController controller,
      RobotConfig robotConfig,
      BooleanSupplier shouldFlipPath,
      PathfinderExt pathfinder,
      Mechanism... driveRequirements) {
    AutoBuilder.configure(
        poseSupplier,
        resetPose,
        robotRelativeSpeedsSupplier,
        output,
        controller,
        robotConfig,
        shouldFlipPath,
        driveRequirements);

    AutoBuilderExt.pathfinder = pathfinder;

    AutoBuilderExt.poseSupplier = poseSupplier;
    AutoBuilderExt.robotRelativeSpeedsSupplier = robotRelativeSpeedsSupplier;
    AutoBuilderExt.output = output;
    AutoBuilderExt.controller = controller;
    AutoBuilderExt.robotConfig = robotConfig;
    AutoBuilderExt.driveRequirements = driveRequirements;
  }

  public static PathfinderExt getPathfinder() {
    return pathfinder;
  }

  public static PathfindingCommandExt pathfindToClosestPose(
      PathEnvironment env,
      List<Pose2d> poses,
      PathConstraints constraints,
      double goalEndVelocity,
      IntConsumer goalSelectedConsumer) {
    return new PathfindingCommandExt(
        env,
        poses,
        constraints,
        goalEndVelocity,
        goalSelectedConsumer,
        poseSupplier,
        robotRelativeSpeedsSupplier,
        output,
        controller,
        robotConfig,
        driveRequirements);
  }

  public static Command pathfindToClosestPoseFlipped(
      PathEnvironment env,
      List<Pose2d> poses,
      PathConstraints constraints,
      double goalEndVelocity,
      IntConsumer goalSelectedConsumer) {
    List<Pose2d> flipped = new ArrayList<>(poses.size());
    for (Pose2d pose : poses) {
      flipped.add(FlippingUtil.flipFieldPose(pose));
    }

    // TODO (Commands v3): org.wpilib.command3.Commands does not exist.
    // Replace with a schedule-time conditional once PathPlanner 2027 + command3
    // factory APIs are checked.
    // Note: a plain `if (AutoBuilder.shouldFlip())` evaluates when this method is
    // called (not when scheduled).
    return AutoBuilder.shouldFlip()
        ? pathfindToClosestPose(env, flipped, constraints, goalEndVelocity, goalSelectedConsumer)
        : pathfindToClosestPose(env, poses, constraints, goalEndVelocity, goalSelectedConsumer);
  }

  public static PathfindingCommandExt pathfindToPose(
      PathEnvironment env, Pose2d pose, PathConstraints constraints) {
    return pathfindToPose(env, pose, constraints, 0);
  }

  public static PathfindingCommandExt pathfindToPose(
      PathEnvironment env, Pose2d pose, PathConstraints constraints, double goalEndVelocity) {
    return pathfindToClosestPose(
        env, Collections.singletonList(pose), constraints, goalEndVelocity, null);
  }

  public static PathfindingCommandExt pathfindToClosestPose(
      PathEnvironment env,
      List<Pose2d> poses,
      PathConstraints constraints,
      IntConsumer goalSelectedConsumer) {
    return pathfindToClosestPose(env, poses, constraints, 0, goalSelectedConsumer);
  }

  public static Command pathfindToPoseFlipped(
      PathEnvironment env, Pose2d pose, PathConstraints constraints) {
    return pathfindToPoseFlipped(env, pose, constraints, 0);
  }

  public static Command pathfindToPoseFlipped(
      PathEnvironment env, Pose2d pose, PathConstraints constraints, double goalEndVelocity) {
    return pathfindToClosestPoseFlipped(
        env, Collections.singletonList(pose), constraints, goalEndVelocity, null);
  }

  public static Command pathfindToClosestPoseFlipped(
      PathEnvironment env,
      List<Pose2d> poses,
      PathConstraints constraints,
      IntConsumer goalSelectedConsumer) {
    return pathfindToClosestPoseFlipped(env, poses, constraints, 0, goalSelectedConsumer);
  }
}