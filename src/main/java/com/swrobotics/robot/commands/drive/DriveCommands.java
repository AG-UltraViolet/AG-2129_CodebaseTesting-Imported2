// src/main/java/com/swrobotics/robot/commands/mechanisms/drive/DriveCommands.java
package com.swrobotics.robot.commands.drive;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.swrobotics.lib.utils.MathUtil;
import com.swrobotics.lib.utils.PolynomialRegression;
import com.swrobotics.robot.config.RobotConstants;
import com.swrobotics.robot.mechanisms.drive.SwerveConfig;
import com.swrobotics.robot.mechanisms.drive.SwerveDriveSubsystem;

import org.wpilib.command3.Command;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

import static org.wpilib.units.Units.Volts;

public final class DriveCommands {
  private DriveCommands() {
  }

  public static Command xLock(SwerveDriveSubsystem drive) {
    return drive.commandXLock();
  }

  public static Command driveRobotRelative(
      SwerveDriveSubsystem drive,
      Supplier<Translation2d> translationSupplier, // m/s
      Supplier<Double> rotationSupplier // rad/s
  ) {
    return drive.run(coroutine -> {
      while (true) {
        Translation2d tx = translationSupplier.get();
        double rot = rotationSupplier.get();

        drive.setControl(new SwerveRequest.RobotCentric()
            .withVelocityX(tx.getX())
            .withVelocityY(tx.getY())
            .withRotationalRate(rot));
        coroutine.yield();
      }
    }).named("DriveRobotRelative");
  }

  public static Command driveFieldRelative(
      SwerveDriveSubsystem drive,
      Supplier<Translation2d> translationSupplier, // m/s
      Supplier<Double> rotationSupplier // rad/s
  ) {
    return drive.run(coroutine -> {
      while (true) {
        Translation2d tx = translationSupplier.get();
        double rot = rotationSupplier.get();

        drive.setControl(new SwerveRequest.FieldCentric()
            .withVelocityX(tx.getX())
            .withVelocityY(tx.getY())
            .withRotationalRate(rot));
        coroutine.yield();
      }
    }).named("DriveFieldRelative");
  }

  public static Command driveFieldRelativeSnapTo180(
      SwerveDriveSubsystem drive,
      Supplier<Translation2d> translationSupplier) {
    return drive.run(coroutine -> {
      PIDController turnPid = new PIDController(
          RobotConstants.kSnapTurnKp.get(), 0, RobotConstants.kSnapTurnKd.get());
      turnPid.enableContinuousInput(-Math.PI, Math.PI);
      turnPid.setTolerance(Math.toRadians(RobotConstants.kSnapThetaDeadzone.get()));
      turnPid.reset();

      while (true) {
        Translation2d tx = translationSupplier.get();
        Rotation2d currentRot = drive.getEstimatedPose().getRotation();
        Rotation2d targetRot = Rotation2d.fromDegrees(180);

        double rotOutput = turnPid.calculate(
            MathUtil.wrap(currentRot.getRadians(), -Math.PI, Math.PI),
            MathUtil.wrap(targetRot.getRadians(), -Math.PI, Math.PI));
        if (turnPid.atSetpoint()) {
          rotOutput = 0.0;
        } else {
          double maxTurnSpeed = UnitConversions.rotationsToRadians(RobotConstants.kSnapMaxTurnSpeed.get());
          rotOutput = Math.clamp(rotOutput, -maxTurnSpeed, maxTurnSpeed);
        }

        drive.setControl(new SwerveRequest.FieldCentric()
            .withVelocityX(tx.getX())
            .withVelocityY(tx.getY())
            .withRotationalRate(rotOutput));
        coroutine.yield();
      }
    }).named("DriveFieldRelativeSnapTo180");
  }

  public static Command driveSnapToTarget(
      SwerveDriveSubsystem drive,
      Supplier<Translation2d> translationSupplier,
      Supplier<Rotation2d> targetRotationSupplier) {
    return drive.run(coroutine -> {
      PIDController turnPid = new PIDController(0, 0, 0);
      turnPid.enableContinuousInput(-Math.PI, Math.PI);

      while (true) {
        turnPid.setPID(RobotConstants.kSnapTurnKp.get(), 0, RobotConstants.kSnapTurnKd.get());

        Pose2d currentPose = drive.getEstimatedPose();
        Rotation2d targetRot = targetRotationSupplier.get();

        double rotOutput = turnPid.calculate(
            currentPose.getRotation().getRadians(),
            targetRot.getRadians());

        double maxSpeed = UnitConversions.rotationsToRadians(RobotConstants.kSnapMaxTurnSpeed.get());
        rotOutput = Math.clamp(rotOutput, -maxSpeed, maxSpeed);

        Translation2d tx = translationSupplier.get();

        drive.setControl(new SwerveRequest.FieldCentric()
            .withVelocityX(tx.getX())
            .withVelocityY(tx.getY())
            .withRotationalRate(rotOutput)
            .withDriveRequestType(SwerveModule.DriveRequestType.Velocity));
        coroutine.yield();
      }
    }).named("DriveSnapToTarget");
  }

  public static Command snapToPose(SwerveDriveSubsystem drive, Supplier<Pose2d> targetPoseSupplier) {
    return drive.run(coroutine -> {
      PIDController driveXPid = new PIDController(
          RobotConstants.kSnapDriveKp.get(), 0, RobotConstants.kSnapDriveKd.get());
      PIDController driveYPid = new PIDController(
          RobotConstants.kSnapDriveKp.get(), 0, RobotConstants.kSnapDriveKd.get());
      PIDController turnPid = new PIDController(
          RobotConstants.kSnapTurnKp.get(), 0, RobotConstants.kSnapTurnKd.get());
      turnPid.enableContinuousInput(-Math.PI, Math.PI);

      while (true) {
        applySnapToPoseStep(drive, targetPoseSupplier.get(), driveXPid, driveYPid, turnPid);
        coroutine.yield();
      }
    }).named("SnapToPose");
  }

  public static Command snapToPoseUntilInTolerance(
      SwerveDriveSubsystem drive,
      Supplier<Pose2d> poseSupplier,
      Supplier<Double> toleranceSupplier) {
    return drive.run(coroutine -> {
      PIDController driveXPid = new PIDController(
          RobotConstants.kSnapDriveKp.get(), 0, RobotConstants.kSnapDriveKd.get());
      PIDController driveYPid = new PIDController(
          RobotConstants.kSnapDriveKp.get(), 0, RobotConstants.kSnapDriveKd.get());
      PIDController turnPid = new PIDController(
          RobotConstants.kSnapTurnKp.get(), 0, RobotConstants.kSnapTurnKd.get());
      turnPid.enableContinuousInput(-Math.PI, Math.PI);

      while (!drive.isCloseTo(poseSupplier.get().getTranslation(), toleranceSupplier.get())) {
        applySnapToPoseStep(drive, poseSupplier.get(), driveXPid, driveYPid, turnPid);
        coroutine.yield();
      }

      drive.setControl(new SwerveRequest.RobotCentric());
    }).named("SnapToPoseUntilInTolerance");
  }

  private static void applySnapToPoseStep(
      SwerveDriveSubsystem drive,
      Pose2d targetPose,
      PIDController driveXPid,
      PIDController driveYPid,
      PIDController turnPid) {
    Pose2d currentPose = drive.getEstimatedPose();

    double xyError = currentPose.getTranslation().getDistance(targetPose.getTranslation());
    double thetaError = MathUtil.absDiffRad(
        currentPose.getRotation().getRadians(),
        targetPose.getRotation().getRadians());

    double xOutput = 0.0;
    double yOutput = 0.0;
    if (xyError > RobotConstants.kSnapXYDeadzone.get()) {
      xOutput = driveXPid.calculate(currentPose.getX(), targetPose.getX());
      yOutput = driveYPid.calculate(currentPose.getY(), targetPose.getY());
    }

    double rotOutput = 0.0;
    if (thetaError > Math.toRadians(RobotConstants.kSnapThetaDeadzone.get())) {
      rotOutput = turnPid.calculate(
          MathUtil.wrap(currentPose.getRotation().getRadians(), -Math.PI, Math.PI),
          MathUtil.wrap(targetPose.getRotation().getRadians(), -Math.PI, Math.PI));
    }

    double maxDriveSpeed = 20.0;
    double driveSpeed = Math.hypot(xOutput, yOutput);
    if (driveSpeed > maxDriveSpeed) {
      double scale = maxDriveSpeed / driveSpeed;
      xOutput *= scale;
      yOutput *= scale;
    }

    double maxTurnSpeed = UnitConversions.rotationsToRadians(7.0);
    rotOutput = Math.clamp(rotOutput, -maxTurnSpeed, maxTurnSpeed);

    drive.setControl(new SwerveRequest.FieldCentric()
        .withVelocityX(xOutput)
        .withVelocityY(yOutput)
        .withRotationalRate(rotOutput));
  }

  public static Command feedforwardCharacterization(SwerveDriveSubsystem drive) {
    return drive.run(coroutine -> {
      List<Double> velocitySamples = new ArrayList<>();
      List<Double> voltageSamples = new ArrayList<>();
      Timer timer = new Timer();

      try {
        // Allow modules to orient forward for 1.0 s
        timer.restart();
        while (!timer.hasElapsed(1.0)) {
          drive.setControl(new SwerveRequest.SysIdSwerveTranslation().withVoltage(Volts.of(0.0)));
          coroutine.yield();
        }

        // Slowly ramp voltage and collect rotor velocity samples
        timer.restart();
        while (true) {
          double voltage = timer.get() * 0.1;

          drive.setControl(new SwerveRequest.SysIdSwerveTranslation().withVoltage(Volts.of(voltage)));

          double metersPerSec = drive.getFFCharacterizationVelocity();
          double wheelRadPerSec = metersPerSec / SwerveConfig.kModuleConstantsFactory.WheelRadius;
          double wheelRotPerSec = UnitConversions.radiansToRotations(wheelRadPerSec);
          double rotorRotPerSec = wheelRotPerSec * SwerveConfig.kModuleConstantsFactory.DriveMotorGearRatio;

          velocitySamples.add(rotorRotPerSec);
          voltageSamples.add(voltage);
          coroutine.yield();
        }
      } finally {
        drive.setControl(new SwerveRequest.SysIdSwerveTranslation().withVoltage(Volts.of(0.0)));

        if (velocitySamples.size() >= 2 && voltageSamples.size() >= 2) {
          double[] velocityArray = new double[velocitySamples.size()];
          double[] voltageArray = new double[voltageSamples.size()];
          for (int i = 0; i < velocityArray.length; i++) {
            velocityArray[i] = velocitySamples.get(i);
            voltageArray[i] = voltageSamples.get(i);
          }

          PolynomialRegression regression = new PolynomialRegression(velocityArray, voltageArray, 1);
          double kS = regression.beta(0);
          double kV = regression.beta(1);
          double r2 = regression.R2();

          System.out.println("FF Characterization Results:");
          System.out.printf("\tR2=%.5f%n", r2);
          System.out.printf("\tkS=%.5f%n", kS);
          System.out.printf("\tkV=%.5f%n", kV);

          Telemetry.log("FF Characterization/kS", kS);
          Telemetry.log("FF Characterization/kV", kV);
          Telemetry.log("FF Characterization/R2", r2);
        }
      }
    }).named("DriveFeedforwardCharacterization");
  }
}