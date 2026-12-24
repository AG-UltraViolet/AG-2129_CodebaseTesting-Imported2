// src/main/java/com/swrobotics/robot/logging/MechanismVisualizer.java
package com.swrobotics.robot.logging;

import com.swrobotics.robot.config.RobotConstants.RobotMode;
import com.swrobotics.robot.config.app.ModeResolver;
import com.swrobotics.robot.mechanisms.elevator.ElevatorSubsystem;
import com.swrobotics.robot.mechanisms.horizontalSlide.HorizontalSlideSubsystem;
import com.swrobotics.robot.mechanisms.intake.IntakeSubsystem;
import com.swrobotics.robot.mechanisms.shooter.ShooterSubsystem;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

public final class MechanismVisualizer {
  private static final double kLoopPeriodSeconds = 0.02;

  private final Field2d simField = new Field2d();

  private final LoggedMechanism2d elevatorCanvas = new LoggedMechanism2d(0.8, 2.0);
  private final LoggedMechanismLigament2d elevatorStageLig;

  private final LoggedMechanism2d shooterCanvas = new LoggedMechanism2d(1.3, 1.0);
  private final LoggedMechanismLigament2d hoodPitchLig;
  private final LoggedMechanismLigament2d flywheelSpokeLig;
  private double flywheelVisualAngleDeg = 0.0;

  private final LoggedMechanism2d slideCanvas = new LoggedMechanism2d(1.2, 0.6);
  private final LoggedMechanismLigament2d slideExtensionLig;

  private final LoggedMechanism2d intakeCanvas = new LoggedMechanism2d(0.8, 0.8);
  private final LoggedMechanismLigament2d intakeStatusLig;

  public MechanismVisualizer() {
    var elevRoot = elevatorCanvas.getRoot("ElevatorBase", 0.40, 0.05);
    elevatorStageLig = elevRoot.append(
        new LoggedMechanismLigament2d("ElevatorStage", 0.10, 90.0, 8.0, new Color8Bit(Color.CYAN)));

    var hoodRoot = shooterCanvas.getRoot("HoodPivot", 0.22, 0.28);
    hoodRoot.append(
        new LoggedMechanismLigament2d("HoodBaseFrame", 0.38, 0.0, 3.0, new Color8Bit(Color.DIM_GRAY)));
    hoodPitchLig = hoodRoot.append(
        new LoggedMechanismLigament2d("AdjustableHoodLine", 0.44, 15.0, 6.0, new Color8Bit(Color.LIME_GREEN)));

    var flywheelCenterRoot = shooterCanvas.getRoot("FlywheelCenter", 0.92, 0.52);
    flywheelSpokeLig = flywheelCenterRoot.append(
        new LoggedMechanismLigament2d("FlywheelSpinSpoke", 0.23, 0.0, 5.0, new Color8Bit(Color.ORANGE)));

    var slideRoot = slideCanvas.getRoot("SlideBase", 0.15, 0.30);
    slideExtensionLig = slideRoot.append(
        new LoggedMechanismLigament2d("SlideCarriage", 0.05, 0.0, 6.0, new Color8Bit(Color.YELLOW)));

    var intakeRoot = intakeCanvas.getRoot("IntakeBase", 0.20, 0.40);
    intakeStatusLig = intakeRoot.append(
        new LoggedMechanismLigament2d("IntakeRoller", 0.40, 0.0, 8.0, new Color8Bit(Color.GRAY)));
  }

  public void update(
      Pose2d robotPose,
      Translation2d targetFieldPosition,
      ShooterSubsystem shooter,
      HorizontalSlideSubsystem slide,
      IntakeSubsystem intake,
      ElevatorSubsystem elevator) {
    simField.setRobotPose(robotPose);
    simField.getObject("Target").setPose(new Pose2d(targetFieldPosition, new Rotation2d()));
    Telemetry.log("SimField", simField);
    Logger.recordOutput("Field/RobotPose", robotPose);
    Logger.recordOutput("Field/TargetPose", new Pose2d(targetFieldPosition, new Rotation2d()));

    elevatorStageLig.setLength(0.10 + elevator.getHeightMeters());
    hoodPitchLig.setAngle(UnitConversions.radiansToDegrees(shooter.getHoodAngleRads()));

    double avgRpm = 0.5 * (shooter.getTopVelocityRpm() + shooter.getBottomVelocityRpm());
    flywheelVisualAngleDeg = (flywheelVisualAngleDeg + (avgRpm / 60.0) * 360.0 * kLoopPeriodSeconds) % 360.0;
    flywheelSpokeLig.setAngle(flywheelVisualAngleDeg);
    slideExtensionLig.setLength(0.05 + slide.getExtensionMeters());
    intakeStatusLig.setColor(
        intake.hasGamePiece() ? new Color8Bit(Color.LIME_GREEN) : new Color8Bit(Color.GRAY));

    Logger.recordOutput("Mechanisms/Elevator2D", elevatorCanvas);
    Logger.recordOutput("Mechanisms/Shooter2D", shooterCanvas);
    Logger.recordOutput("Mechanisms/HorizontalSlide2D", slideCanvas);
    Logger.recordOutput("Mechanisms/Intake2D", intakeCanvas);

    RobotMode mode = ModeResolver.getMode();
    if (mode == RobotMode.SIM || mode == RobotMode.LOG) {
      Logger.recordOutput(
          "Mechanism3d/Elevator", new Pose3d(0.0, 0.0, elevator.getHeightMeters(), new Rotation3d()));
      Logger.recordOutput("Mechanism3d/Shooter", new Pose3d(0.92, 0.52, 0.14, new Rotation3d()));
      Logger.recordOutput("Mechanism3d/Intake", new Pose3d(0.32, 0.0, 0.14, new Rotation3d()));
    }
  }
}