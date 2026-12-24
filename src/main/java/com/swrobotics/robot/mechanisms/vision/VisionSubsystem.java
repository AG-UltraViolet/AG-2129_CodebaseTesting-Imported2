// src/main/java/com/swrobotics/robot/subsystems/vision/VisionSubsystem.java
package com.swrobotics.robot.mechanisms.vision;

import com.swrobotics.robot.logging.FieldView;
import com.swrobotics.robot.mechanisms.drive.SwerveDriveSubsystem;
import com.swrobotics.robot.mechanisms.vision.limelight.LimelightCamera;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import java.util.ArrayList;
import java.util.List;

public final class VisionSubsystem implements Mechanism {
  private final SwerveDriveSubsystem drive;
  private final List<LimelightCamera> cameras;

  private boolean ignoreUpdates;

  public VisionSubsystem(SwerveDriveSubsystem drive) {
    this.drive = drive;

    // Correctly handles your three-camera setup
    cameras = List.of(
        new LimelightCamera(
            "limelight-f",
            VisionConfig.kLimelightFrontLocation,
            VisionConfig.kLimelightConfig)
    // new LimelightCamera(
    // "limelight-r",
    // VisionConstants.kLimelightRightLocation,
    // VisionConstants.kLimelightConfig),
    // new LimelightCamera(
    // "limelight-b",
    // VisionConstants.kLimelightBackLocation,
    // VisionConstants.kLimelightConfig)
    );

    ignoreUpdates = false;
    setDefaultCommand(run(co -> {
      while (true) {
        ignoreUpdates = false;
        co.yield();
      }
    }).named("VisionDefault"));
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public Command commandIgnoreUpdates() {
    return run(co -> {
      while (true) {
        ignoreUpdates = true;
        co.yield();
      }
    }).named("VisionIgnoreUpdates");
  }

  public void periodic() {
    Pose2d currentPose = drive.getEstimatedPose();
    ChassisVelocities currentSpeeds = drive.getRobotRelativeSpeeds();

    double yaw = currentPose.getRotation().getDegrees();
    double yawRate = Math.toDegrees(currentSpeeds.omega);

    // Feed the robot orientation to all Limelights for MegaTag 2 positioning
    for (LimelightCamera camera : cameras) {
      camera.updateRobotState(yaw, yawRate);
    }

    // Use MT2 when moving to avoid MT1 motion blur/latency artifacts
    boolean useMegaTag2 = Math.hypot(currentSpeeds.vx, currentSpeeds.vy) > VisionConfig.kVisionMT2SpeedThreshold;

    List<LimelightCamera.Update> updates = new ArrayList<>();
    for (LimelightCamera camera : cameras) {
      camera.getNewUpdates(updates, useMegaTag2);
    }

    // Visualize what the cameras see
    Pose2d[] poses = new Pose2d[updates.size()];
    for (int i = 0; i < poses.length; i++) {
      poses[i] = updates.get(i).pose();
    }
    FieldView.visionEstimates.setPoses(poses);

    if (ignoreUpdates) {
      return;
    }

    // Apply measurements to the swerve drivetrain's pose estimator
    for (LimelightCamera.Update update : updates) {
      drive.addVisionMeasurement(update.pose(), update.timestamp(), update.stdDevs());
    }
  }
}