// src/main/java/com/swrobotics/robot/commands/mechanisms/drive/CharacterizeWheelsCommand.java
package com.swrobotics.robot.commands.drive;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.swrobotics.robot.mechanisms.drive.SwerveConfig;
import com.swrobotics.robot.mechanisms.drive.SwerveDriveSubsystem;

import org.wpilib.command3.Command;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.util.MathUtil;
import org.wpilib.telemetry.Telemetry;

/**
 * Command factory to measure the effective wheel radius on the field carpet.
 */
public final class CharacterizeWheelsCommand {
  private static final double ROTATION_SPEED = Math.PI; // rad/s

  private CharacterizeWheelsCommand() {
  }

  public static Command create(SwerveDriveSubsystem drive) {
    return drive.run(coroutine -> {
      SwerveModulePosition[] startingPositions = drive.getModulePositions().clone();
      double gyroAccumulatorRad = 0.0;
      double lastGyroRad = drive.getRawGyroRotation().getRadians();

      try {
        while (true) {
          drive.setControl(new SwerveRequest.RobotCentric()
              .withRotationalRate(ROTATION_SPEED));

          double currentGyroRad = drive.getRawGyroRotation().getRadians();
          gyroAccumulatorRad += MathUtil.angleModulus(currentGyroRad - lastGyroRad);
          lastGyroRad = currentGyroRad;

          coroutine.yield();
        }
      } finally {
        drive.setControl(new SwerveRequest.RobotCentric());

        SwerveModulePosition[] endingPositions = drive.getModulePositions();
        double averageWheelDisplacement = 0.0;
        for (int i = 0; i < 4; i++) {
          averageWheelDisplacement += Math.abs(endingPositions[i].distance - startingPositions[i].distance);
        }
        averageWheelDisplacement /= 4.0;

        if (averageWheelDisplacement > 1e-6) {
          double correctionScalar = (gyroAccumulatorRad * SwerveConfig.kDriveRadius) / averageWheelDisplacement;
          double correctedRadius = SwerveConfig.kModuleConstantsFactory.WheelRadius * correctionScalar;

          DriverStationErrors.reportWarning(
              "Corrected wheel radius: " + correctedRadius, false);
          Telemetry.log("Drive/Corrected wheel radius", correctedRadius);
        }
      }
    }).named("CharacterizeWheels");
  }
}