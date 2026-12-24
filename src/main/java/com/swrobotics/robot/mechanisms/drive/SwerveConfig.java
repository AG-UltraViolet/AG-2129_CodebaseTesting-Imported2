// src/main/java/com/swrobotics/robot/subsystems/swerve/SwerveConfig.java
package com.swrobotics.robot.mechanisms.drive;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.swrobotics.lib.net.NTDouble;
import com.swrobotics.lib.net.NTEntry;
import com.swrobotics.robot.config.IOAllocation;
import com.swrobotics.robot.config.RobotConstants;

import org.wpilib.framework.RobotBase;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.system.DCMotor;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;

public final class SwerveConfig {
  // TODO: update for MK5n

  public static final double kOdometryUpdateFreq = 200; // Hz
  public static final Matrix<N3, N1> kOdometryStdDevs = VecBuilder.fill(0.005, 0.005, 0.001);

  public static final double kDriveStatorCurrentLimit = 60; // A
  public static final double kDriveSupplyCurrentLimit = 40; // A
  public static final double kDriveCurrentLimitTime = 0.25; // sec

  public static final double kDriveWheelCOF = 1.2; // TODO: Measure

  public static final double kDriveWheelSpacingX = 63.0 / 100; // m
  public static final double kDriveWheelSpacingY = 55.3 / 100; // m
  public static final double kDriveRadius = Math.hypot(kDriveWheelSpacingX / 2, kDriveWheelSpacingY / 2);

  public static final NTEntry<Double> kFrontLeftOffset = new NTDouble("Drive/Modules/Front Left Offset (rot)",
      -0.08935546875).setPersistent();
  public static final NTEntry<Double> kFrontRightOffset = new NTDouble("Drive/Modules/Front Right Offset (rot)",
      0.918701171875).setPersistent();
  public static final NTEntry<Double> kBackLeftOffset = new NTDouble("Drive/Modules/Back Left Offset (rot)",
      0.1923828125).setPersistent();
  public static final NTEntry<Double> kBackRightOffset = new NTDouble("Drive/Modules/Back Right Offset (rot)",
      -0.416015625).setPersistent();

  public static final SwerveModuleInfo[] kSwerveModuleInfos = {
      new SwerveModuleInfo(
          IOAllocation.CAN.kSwerveFL, kDriveWheelSpacingX / 2, kDriveWheelSpacingY / 2, kFrontLeftOffset, "Front Left"),
      new SwerveModuleInfo(
          IOAllocation.CAN.kSwerveFR, kDriveWheelSpacingX / 2, -kDriveWheelSpacingY / 2, kFrontRightOffset,
          "Front Right"),
      new SwerveModuleInfo(
          IOAllocation.CAN.kSwerveBL, -kDriveWheelSpacingX / 2, kDriveWheelSpacingY / 2, kBackLeftOffset, "Back Left"),
      new SwerveModuleInfo(
          IOAllocation.CAN.kSwerveBR, -kDriveWheelSpacingX / 2, -kDriveWheelSpacingY / 2, kBackRightOffset,
          "Back Right")
  };

  public static final SwerveDrivetrainConstants<Pigeon2Configuration> kDrivetrainConstants = createDrivetrainConstants();

  private static SwerveDrivetrainConstants<Pigeon2Configuration> createDrivetrainConstants() {
    var constants = new SwerveDrivetrainConstants<Pigeon2Configuration>()
        .withNetwork(new CANBus(IOAllocation.CAN.kSwerveBus))
        .withPigeonConfigs(new Pigeon2Configuration());
    // Phoenix 6 26.70 alpha/beta: set Pigeon2Id directly if withPigeon2Id(...) was
    // removed
    constants.Pigeon2Id = IOAllocation.CAN.kGyro.id();
    return constants;
  }

  public static final SwerveModuleConstantsFactory<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> kModuleConstantsFactory = new SwerveModuleConstantsFactory<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
      .withDriveMotorGearRatio((50.0 / 16) * (16.0 / 28) * (45.0 / 15))
      .withSteerMotorGearRatio(150.0 / 7)
      .withCouplingGearRatio(50.0 / 16)
      .withWheelRadius(Meters.of(0.0485603333))
      .withSteerMotorGains(new Slot0Configs().withKP(50).withKD(0.01).withKV(0.1))
      .withDriveMotorGains(new Slot0Configs().withKP(0.35).withKD(0).withKV(0.012621).withKS(0.22109))
      .withSteerMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
      .withDriveMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
      .withSlipCurrent(Amps.of(80))
      .withSpeedAt12Volts(MetersPerSecond.of(RobotConstants.kDriveMaxAchievableSpeed))
      .withFeedbackSource(SteerFeedbackType.FusedCANcoder)
      .withDriveMotorInitialConfigs(new TalonFXConfiguration())
      .withSteerMotorInitialConfigs(new TalonFXConfiguration())
      .withEncoderInitialConfigs(new CANcoderConfiguration());

  static {
    if (RobotBase.isSimulation()) {
      kModuleConstantsFactory.DriveMotorGains
          .withKV(0.12612)
          .withKS(0.22510);
    }
  }

  public static final RobotConfig kPathPlannerRobotConfig = new RobotConfig(
      RobotConstants.kRobotMass,
      RobotConstants.kRobotMOI,
      new ModuleConfig(
          SwerveConfig.kModuleConstantsFactory.WheelRadius,
          RobotConstants.kDriveMaxAchievableSpeed,
          SwerveConfig.kDriveWheelCOF,
          DCMotor.getKrakenX60Foc(1).withReduction(SwerveConfig.kModuleConstantsFactory.DriveMotorGearRatio),
          SwerveConfig.kDriveStatorCurrentLimit,
          1),
      kSwerveModuleInfos[0].position(),
      kSwerveModuleInfos[1].position(),
      kSwerveModuleInfos[2].position(),
      kSwerveModuleInfos[3].position());
}