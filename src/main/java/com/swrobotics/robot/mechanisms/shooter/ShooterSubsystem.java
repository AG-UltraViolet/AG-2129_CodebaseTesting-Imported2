// src/main/java/com/swrobotics/robot/mechanisms/shooter/ShooterSubsystem.java
package com.swrobotics.robot.mechanisms.shooter;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.UnitConversions;

import java.util.function.Supplier;

public class ShooterSubsystem implements Mechanism {
  public enum State {
    IDLE, PRESET_SHOT, AUTO_AIM, MANUAL_CALIBRATION
  }

  private final ShooterIO io;
  private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();
  private final ShooterTable shooterTable;
  private final Debouncer readyDebouncer = new Debouncer(ShooterConfig.kReadySettleSeconds,
      Debouncer.DebounceType.RISING);

  private State currentState = State.AUTO_AIM;
  private double targetTopRpm = 0.0;
  private double targetBottomRpm = 0.0;
  private double targetHoodAngleRads = ShooterConfig.kHoodMinAngleRads;
  private boolean solutionValid = false;
  private String blockingReason = "INIT";
  private Rotation2d desiredTurretFieldYaw = new Rotation2d();

  private Supplier<Pose2d> poseSupplier = Pose2d::new;
  private Supplier<ChassisVelocities> fieldSpeedsSupplier = ChassisVelocities::new;
  private Translation2d targetFieldPosition = new Translation2d();
  private boolean movingCompensationEnabled = true;

  public ShooterSubsystem(ShooterIO io) {
    this.io = io;
    this.shooterTable = new ShooterTable(ShooterConfig.kDefaultShotSamples);
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public void configureAimSuppliers(
      Supplier<Pose2d> poseSupplier, Supplier<ChassisVelocities> fieldSpeedsSupplier) {
    this.poseSupplier = poseSupplier;
    this.fieldSpeedsSupplier = fieldSpeedsSupplier;
  }

  public void setTargetFieldPosition(Translation2d targetFieldPos) {
    this.targetFieldPosition = targetFieldPos;
  }

  public Translation2d getTargetFieldPosition() {
    return targetFieldPosition;
  }

  public void setMovingCompensationEnabled(boolean enabled) {
    this.movingCompensationEnabled = enabled;
  }

  public void setState(State state) {
    this.currentState = state;
  }

  public void setManualOrPresetTargets(double topRpm, double bottomRpm, double hoodAngleRads) {
    this.targetTopRpm = topRpm;
    this.targetBottomRpm = bottomRpm;
    this.targetHoodAngleRads = hoodAngleRads;
  }

  public Rotation2d getDesiredTurretFieldYaw() {
    return desiredTurretFieldYaw;
  }

  public double getHoodAngleRads() {
    return inputs.hoodAngleRads;
  }

  public double getTopVelocityRpm() {
    return inputs.topVelocityRpm;
  }

  public double getBottomVelocityRpm() {
    return inputs.bottomVelocityRpm;
  }

  public boolean isReady() {
    boolean rawReady = solutionValid
        && inputs.hoodHomed
        && currentState != State.IDLE
        && Math.abs(inputs.topVelocityRpm - targetTopRpm) <= ShooterConfig.kFlywheelToleranceRpm
        && Math.abs(inputs.bottomVelocityRpm - targetBottomRpm) <= ShooterConfig.kFlywheelToleranceRpm
        && Math.abs(inputs.hoodAngleRads - targetHoodAngleRads) <= ShooterConfig.kHoodToleranceRads;

    return readyDebouncer.calculate(rawReady);
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Shooter", inputs);

    double measuredDistance = 0.0;

    switch (currentState) {
      case IDLE:
        solutionValid = false;
        blockingReason = "IDLE";
        targetTopRpm = 0.0;
        targetBottomRpm = 0.0;
        targetHoodAngleRads = ShooterConfig.kHoodMinAngleRads;
        io.stop();
        io.setHoodAngle(targetHoodAngleRads);
        break;

      case PRESET_SHOT:
      case MANUAL_CALIBRATION:
        solutionValid = true;
        blockingReason = "OK";
        io.setFlywheelVelocity(targetTopRpm, targetBottomRpm);
        io.setHoodAngle(targetHoodAngleRads);
        break;

      case AUTO_AIM:
        ShooterTable.ShotSolution sol = shooterTable.calculateAimSolution(
            poseSupplier.get(),
            targetFieldPosition,
            fieldSpeedsSupplier.get(),
            movingCompensationEnabled);
        measuredDistance = sol.effectiveDistanceMeters();
        solutionValid = sol.isValid();
        blockingReason = sol.blockingReason();
        desiredTurretFieldYaw = sol.targetFieldYaw();

        if (sol.isValid()) {
          targetTopRpm = sol.topRpm();
          targetBottomRpm = sol.bottomRpm();
          targetHoodAngleRads = sol.hoodAngleRads();
          io.setFlywheelVelocity(targetTopRpm, targetBottomRpm);
          io.setHoodAngle(targetHoodAngleRads);
        } else {
          targetTopRpm = 0.0;
          targetBottomRpm = 0.0;
          io.stop();
          io.setHoodAngle(ShooterConfig.kHoodMinAngleRads);
        }
        break;
    }

    Logger.recordOutput("Shooter/State", currentState.toString());
    Logger.recordOutput("Shooter/AimDistanceMeters", measuredDistance);
    Logger.recordOutput("Shooter/TargetTopRpm", targetTopRpm);
    Logger.recordOutput("Shooter/TargetBottomRpm", targetBottomRpm);
    Logger.recordOutput("Shooter/TargetHoodDeg", UnitConversions.radiansToDegrees(targetHoodAngleRads));
    Logger.recordOutput("Shooter/MeasuredHoodDeg", UnitConversions.radiansToDegrees(inputs.hoodAngleRads));
    Logger.recordOutput("Shooter/SolutionValid", solutionValid);
    Logger.recordOutput("Shooter/BlockingReason", blockingReason);
    Logger.recordOutput("Shooter/IsReady", isReady());
  }
}