// src/main/java/com/swrobotics/robot/RobotContainer.java
package com.swrobotics.robot;

import com.swrobotics.lib.pathfinding.PathEnvironment;
import com.swrobotics.robot.commands.autonomous.AutoSelector;
import com.swrobotics.robot.config.FieldConstants;
import com.swrobotics.robot.config.app.ConfigValidator;
import com.swrobotics.robot.config.app.ModeResolver;
import com.swrobotics.robot.control.Controlboard;
import com.swrobotics.robot.logging.MechanismVisualizer;
import com.swrobotics.robot.mechanisms.drive.*;
import com.swrobotics.robot.mechanisms.elevator.*;
import com.swrobotics.robot.mechanisms.horizontalSlide.*;
import com.swrobotics.robot.mechanisms.intake.*;
import com.swrobotics.robot.mechanisms.leds.*;
import com.swrobotics.robot.mechanisms.pathfinding.PathfindingManager;
import com.swrobotics.robot.mechanisms.shooter.*;
import com.swrobotics.robot.mechanisms.superstructure.Superstructure;
import com.swrobotics.robot.mechanisms.vision.VisionSubsystem;

import org.wpilib.command3.Command;
import org.wpilib.math.kinematics.ChassisVelocities;

import java.util.function.Supplier;

public class RobotContainer {
  public final SwerveDriveSubsystem drive;
  public final VisionSubsystem vision;
  public final Controlboard controlboard;
  public final ShooterSubsystem shooter;
  public final HorizontalSlideSubsystem slide;
  public final IntakeSubsystem intake;
  public final ElevatorSubsystem elevator;
  public final LedSubsystem leds;
  public final Superstructure superstructure;

  private final PathfindingManager pathfindingManager;
  private final AutoSelector autoSelector;
  private final MechanismVisualizer visualizer;

  public RobotContainer() {
    ConfigValidator.validateAll();
    pathfindingManager = new PathfindingManager(0.45, "2026_field.json");

    switch (ModeResolver.getMode()) {
      case REAL -> {
        drive = new SwerveDriveSubsystem(new CtreSwerveIO(), pathfindingManager);
        shooter = new ShooterSubsystem(new ShooterIOReal());
        slide = new HorizontalSlideSubsystem(new HorizontalSlideIOReal());
        intake = new IntakeSubsystem(new IntakeIOReal());
        elevator = new ElevatorSubsystem(new ElevatorIOReal());
        leds = new LedSubsystem(new LedIOReal());
      }
      case SIM -> {
        drive = new SwerveDriveSubsystem(new SimSwerveIO(), pathfindingManager);
        shooter = new ShooterSubsystem(new ShooterIOSim());
        slide = new HorizontalSlideSubsystem(new HorizontalSlideIOSim());
        intake = new IntakeSubsystem(new IntakeIOSim());
        elevator = new ElevatorSubsystem(new ElevatorIOSim());
        leds = new LedSubsystem(new LedIOSim());
      }
      default -> {
        drive = new SwerveDriveSubsystem(new SwerveIO() {
        }, pathfindingManager);
        shooter = new ShooterSubsystem(new ShooterIO() {
        });
        slide = new HorizontalSlideSubsystem(new HorizontalSlideIO() {
        });
        intake = new IntakeSubsystem(new IntakeIO() {
        });
        elevator = new ElevatorSubsystem(new ElevatorIO() {
        });
        leds = new LedSubsystem(new LedIO() {
        });
      }
    }

    vision = new VisionSubsystem(drive);
    Supplier<ChassisVelocities> fieldSpeeds = () -> {
      var vel = drive.getFieldRelativeVelocity();
      return new ChassisVelocities(vel.getX(), vel.getY(), drive.getRobotRelativeSpeeds().omega);
    };
    shooter.configureAimSuppliers(drive::getEstimatedPose, fieldSpeeds);
    shooter.setTargetFieldPosition(FieldConstants.kExampleScoringTargetBlue.getTranslation());
    shooter.setMovingCompensationEnabled(true);

    superstructure = new Superstructure(shooter, slide, intake, elevator, leds, drive::getEstimatedPose);
    visualizer = new MechanismVisualizer();
    controlboard = new Controlboard(this);
    autoSelector = new AutoSelector();
  }

  public PathEnvironment getPathfindingEnvironment() {
    return pathfindingManager.getEnvironment();
  }

  public void updateVisualization() {
    visualizer.update(
        drive.getEstimatedPose(), shooter.getTargetFieldPosition(), shooter, slide, intake, elevator);
  }

  public void disabledStart() {
    superstructure.requestGoal(Superstructure.Goal.SAFE_STOP);
  }

  public double getAutoDelay() {
    return autoSelector.getAutoDelay();
  }

  public Command getAutonomousCommand() {
    return autoSelector.getCommand();
  }
}