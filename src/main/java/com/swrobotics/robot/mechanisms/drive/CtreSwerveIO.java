// src/main/java/com/swrobotics/robot/subsystems/swerve/CtreSwerveIO.java
package com.swrobotics.robot.mechanisms.drive;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.swrobotics.lib.net.NTEntry;
import com.swrobotics.robot.mechanisms.music.MusicSubsystem;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.units.measure.Angle;

public class CtreSwerveIO implements SwerveIO {
  private final SwerveDrivetrain<TalonFX, TalonFX, CANcoder, Pigeon2> drivetrain;

  public CtreSwerveIO() {
    int kModuleCount = SwerveConfig.kSwerveModuleInfos.length;
    var moduleConstants = new SwerveModuleConstants[kModuleCount];
    for (int i = 0; i < kModuleCount; i++) {
      SwerveModuleInfo info = SwerveConfig.kSwerveModuleInfos[i];
      moduleConstants[i] = SwerveConfig.kModuleConstantsFactory.createModuleConstants(
          info.turnId(),
          info.driveId(),
          info.encoderId(),
          info.offset().get(),
          info.position().getX(),
          info.position().getY(),
          false,
          true,
          false);
    }

    drivetrain = new SwerveDrivetrain<>(
        TalonFX::new,
        TalonFX::new,
        CANcoder::new,
        Pigeon2::new,
        SwerveConfig.kDrivetrainConstants,
        SwerveConfig.kOdometryUpdateFreq,
        SwerveConfig.kOdometryStdDevs,
        // Overridden by the standard deviations given to
        // drivetrain.addVisionMeasurement()
        VecBuilder.fill(0.6, 0.6, 0.6),
        moduleConstants);

    for (int i = 0; i < kModuleCount; i++) {
      SwerveModule<TalonFX, TalonFX, CANcoder> module = drivetrain.getModule(i);
      MusicSubsystem.getInstance().addInstrument(module.getDriveMotor());
      MusicSubsystem.getInstance().addInstrument(module.getSteerMotor());

      CurrentLimitsConfigs driveLimits = new CurrentLimitsConfigs()
          .withStatorCurrentLimit(SwerveConfig.kDriveStatorCurrentLimit)
          .withSupplyCurrentLowerLimit(SwerveConfig.kDriveSupplyCurrentLimit)
          .withSupplyCurrentLowerTime(SwerveConfig.kDriveCurrentLimitTime);
      module.getDriveMotor().getConfigurator().apply(driveLimits);
    }
  }

  @Override
  public void updateInputs(Inputs inputs) {
    SwerveDrivetrain.SwerveDriveState state = drivetrain.getState();
    inputs.estPose = state.Pose;
    inputs.robotRelSpeeds = state.Velocity;
    inputs.moduleStates = state.ModuleVelocities;
    inputs.moduleTargets = state.ModuleTargets;
    inputs.modulePositions = state.ModulePositions;
    inputs.odometryPeriod = state.OdometryPeriod;
    inputs.successfulDaqs = state.SuccessfulDaqs;
    inputs.failedDaqs = state.FailedDaqs;
    inputs.rawGyroRotation = state.RawHeading;
  }

  @Override
  public void setControl(SwerveRequest request) {
    drivetrain.setControl(request);
  }

  @Override
  public void resetPose(Pose2d pose) {
    drivetrain.resetPose(pose);
  }

  @Override
  public void resetRotation(Rotation2d rotation) {
    drivetrain.resetRotation(rotation);
  }

  @Override
  public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
    drivetrain.addVisionMeasurement(pose, timestamp, stdDevs);
  }

  @Override
  public void calibrateModuleOffsets() {
    SwerveModule<TalonFX, TalonFX, CANcoder>[] modules = drivetrain.getModules();
    for (int i = 0; i < modules.length; i++) {
      CANcoder canCoder = modules[i].getEncoder();
      NTEntry<Double> offset = SwerveConfig.kSwerveModuleInfos[i].offset();

      StatusSignal<Angle> canCoderPos = canCoder.getAbsolutePosition();
      canCoderPos.waitForUpdate(1);
      double position = canCoderPos.getValueAsDouble();

      offset.set(offset.get() - position);
      canCoder.getConfigurator().apply(new MagnetSensorConfigs().withMagnetOffset(offset.get()));
    }
  }

  public SwerveDrivetrain<TalonFX, TalonFX, CANcoder, Pigeon2> getDrivetrain() {
    return drivetrain;
  }
}