// src/main/java/com/swrobotics/robot/subsystems/swerve/SwerveDriveSubsystem.java
package com.swrobotics.robot.mechanisms.drive;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.SwerveDriveBrake;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.swrobotics.lib.net.NTBoolean;
import com.swrobotics.lib.pathfinding.pathplanner.AutoBuilderExt;
import com.swrobotics.robot.config.RobotConstants;
import com.swrobotics.robot.config.RobotConstants.RobotMode;
import com.swrobotics.robot.config.app.ModeResolver;
import com.swrobotics.robot.logging.FieldView;
import com.swrobotics.robot.mechanisms.pathfinding.PathfindingManager;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public final class SwerveDriveSubsystem implements Mechanism {
  private static final NTBoolean CALIBRATE = new NTBoolean("Drive/Modules/Calibrate", false);

  private final SwerveIO io;
  private final SwerveIO.Inputs inputs = new SwerveIO.Inputs();

  // Points all four swerve wheels radially inward toward the robot center
  // (X-pattern) at 0 m/s
  private final SwerveDriveBrake xLockRequest = new SwerveDriveBrake()
      .withDriveRequestType(SwerveModule.DriveRequestType.Velocity);

  private boolean xLockActive = false;

  public SwerveDriveSubsystem(SwerveIO io, PathfindingManager pathfindingManager) {
    this.io = io;

    // Pull initial state so pose/speeds are valid immediately on boot
    io.updateInputs(inputs);

    // Spawn at a clear, visible starting position on the 2026 field in simulation
    if (ModeResolver.getMode() == RobotMode.SIM) {
      Pose2d simStartPose = new Pose2d(2.0, 4.0, new Rotation2d());
      resetPose(simStartPose);
      io.updateInputs(inputs);
    }

    AutoBuilderExt.configure(
        this::getEstimatedPose,
        this::resetPose,
        this::getRobotRelativeSpeeds,
        (speeds, feedforwards) -> setControl(new SwerveRequest.ApplyRobotSpeeds()
            .withSpeeds(speeds)
            .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
            .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons())
            .withDriveRequestType(SwerveModule.DriveRequestType.Velocity)),
        new PPHolonomicDriveController(
            new PIDConstants(RobotConstants.kAutoDriveKp, 0.0),
            new PIDConstants(RobotConstants.kAutoTurnKp.get(), 0.0)),
        SwerveConfig.kPathPlannerRobotConfig,
        () -> {
          var alliance = MatchState.getAlliance();
          return alliance.isPresent() && alliance.get() == Alliance.RED;
        },
        pathfindingManager.getPathfinder(),
        this);

    setupPathLogging();
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  private void setupPathLogging() {
    PathPlannerLogging.setLogActivePathCallback((path) -> {
      if (path != null) {
        FieldView.pathPlannerPath.setPoses(path);
        Logger.recordOutput("Drive/ActivePath", path.toArray(new Pose2d[0]));
      }
    });
    PathPlannerLogging.setLogTargetPoseCallback((target) -> {
      if (target != null) {
        FieldView.pathPlannerSetpoint.setPose(target);
        Logger.recordOutput("Drive/PathSetpoint", target);
      }
    });
  }

  public void setControl(SwerveRequest request) {
    xLockActive = (request == xLockRequest);
    io.setControl(request);
  }

  public ChassisVelocities getRobotRelativeSpeeds() {
    return inputs.robotRelSpeeds;
  }

  public SwerveModulePosition[] getModulePositions() {
    return inputs.modulePositions;
  }

  public Pose2d getEstimatedPose() {
    return inputs.estPose;
  }

  public boolean isCloseTo(Translation2d position, double tolerance) {
    return getEstimatedPose().getTranslation().getDistance(position) <= tolerance;
  }

  public void resetRotation(Rotation2d robotRotation) {
    io.resetRotation(robotRotation);
  }

  public void resetPose(Pose2d robotPose) {
    io.resetPose(robotPose);
  }

  public void addVisionMeasurement(Pose2d robotPose, double timestamp, Matrix<N3, N1> stdDevs) {
    io.addVisionMeasurement(robotPose, timestamp, stdDevs);
  }

  /**
   * Engages X-mode brake: aims all four modules inward toward the chassis center
   * at 0 m/s.
   */
  public void lockModules() {
    setControl(xLockRequest);
  }

  public boolean isXLockActive() {
    return xLockActive;
  }

  public Rotation2d getRawGyroRotation() {
    return inputs.rawGyroRotation;
  }

  public double getFFCharacterizationVelocity() {
    if (inputs.moduleStates == null || inputs.moduleStates.length == 0) {
      return 0.0;
    }
    double avgVelocity = 0.0;
    for (SwerveModuleVelocity state : inputs.moduleStates) {
      avgVelocity += Math.abs(state.velocity);
    }
    return avgVelocity / inputs.moduleStates.length;
  }

  public Translation2d getFieldRelativeVelocity() {
    ChassisVelocities robotRel = inputs.robotRelSpeeds;
    return new Translation2d(robotRel.vx, robotRel.vy)
        .rotateBy(inputs.estPose.getRotation());
  }

  /**
   * Continuously holds the swerve modules in an inward-facing X pattern until
   * canceled.
   */
  public Command commandXLock() {
    return run(coroutine -> {
      try {
        while (true) {
          lockModules();
          coroutine.yield();
        }
      } finally {
        xLockActive = false;
      }
    }).named("SwerveXLock");
  }

  public Command commandLockModules() {
    return commandXLock();
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive", inputs);

    FieldView.robotPose.setPose(inputs.estPose);
    Logger.recordOutput("Drive/EstimatedPose", inputs.estPose);
    Logger.recordOutput("Drive/ModuleStates", inputs.moduleStates);
    Logger.recordOutput("Drive/ModuleTargets", inputs.moduleTargets);
    Logger.recordOutput("Drive/XLockActive", xLockActive);

    if (CALIBRATE.get()) {
      CALIBRATE.set(false);
      io.calibrateModuleOffsets();
    }
  }
}