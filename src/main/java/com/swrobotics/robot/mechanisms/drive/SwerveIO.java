package com.swrobotics.robot.mechanisms.drive;

import com.ctre.phoenix6.swerve.SwerveRequest;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public interface SwerveIO {
  final class Inputs implements LoggableInputs {
    public Pose2d estPose = new Pose2d();
    public ChassisVelocities robotRelSpeeds = new ChassisVelocities();
    public SwerveModuleVelocity[] moduleStates = new SwerveModuleVelocity[] {
        new SwerveModuleVelocity(), new SwerveModuleVelocity(),
        new SwerveModuleVelocity(), new SwerveModuleVelocity()
    };
    public SwerveModuleVelocity[] moduleTargets = new SwerveModuleVelocity[] {
        new SwerveModuleVelocity(), new SwerveModuleVelocity(),
        new SwerveModuleVelocity(), new SwerveModuleVelocity()
    };
    public SwerveModulePosition[] modulePositions = new SwerveModulePosition[] {
        new SwerveModulePosition(), new SwerveModulePosition(),
        new SwerveModulePosition(), new SwerveModulePosition()
    };
    public double odometryPeriod = 0.005;
    public int successfulDaqs = 0;
    public int failedDaqs = 0;
    public Rotation2d rawGyroRotation = new Rotation2d();

    @Override
    public void toLog(LogTable table) {
      table.put("pose", estPose);
      table.put("robotRelSpeeds", robotRelSpeeds);
      table.put("moduleStates", moduleStates);
      table.put("moduleTargets", moduleTargets);
      table.put("modulePositions", modulePositions);
      table.put("odometryPeriod", odometryPeriod);
      table.put("successfulDaqs", successfulDaqs);
      table.put("failedDaqs", failedDaqs);
      table.put("rawGyroRotation", rawGyroRotation);
    }

    @Override
    public void fromLog(LogTable table) {
      estPose = table.get("pose", estPose);
      robotRelSpeeds = table.get("robotRelSpeeds", robotRelSpeeds);
      moduleStates = table.get("moduleStates", moduleStates);
      moduleTargets = table.get("moduleTargets", moduleTargets);
      modulePositions = table.get("modulePositions", modulePositions);
      odometryPeriod = table.get("odometryPeriod", odometryPeriod);
      successfulDaqs = table.get("successfulDaqs", successfulDaqs);
      failedDaqs = table.get("failedDaqs", failedDaqs);
      rawGyroRotation = table.get("rawGyroRotation", rawGyroRotation);
    }
  }

  default void updateInputs(Inputs inputs) {
  }

  default void setControl(SwerveRequest request) {
  }

  default void resetPose(Pose2d pose) {
  }

  default void resetRotation(Rotation2d rotation) {
  }

  default void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
  }

  default void calibrateModuleOffsets() {
  }
}