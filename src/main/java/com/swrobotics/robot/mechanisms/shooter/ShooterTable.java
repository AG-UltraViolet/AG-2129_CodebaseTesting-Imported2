// src/main/java/com/swrobotics/robot/subsystems/shooter/ShooterTable.java
package com.swrobotics.robot.mechanisms.shooter;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

public final class ShooterTable {
  public record Sample(
      double distanceMeters,
      double topRpm,
      double bottomRpm,
      double hoodAngleRads,
      double flightTimeSeconds) {
  }

  public record ShotSolution(
      boolean isValid,
      String blockingReason,
      double effectiveDistanceMeters,
      double topRpm,
      double bottomRpm,
      double hoodAngleRads,
      double flightTimeSeconds,
      Rotation2d targetFieldYaw) {
    public static ShotSolution invalid(String reason, double distanceMeters, Rotation2d yaw) {
      return new ShotSolution(
          false, reason, distanceMeters, 0.0, 0.0, ShooterConfig.kHoodMinAngleRads, 0.0, yaw);
    }
  }

  private final List<Sample> sortedSamples;
  private final double minDistanceMeters;
  private final double maxDistanceMeters;

  public ShooterTable(List<Sample> samples) {
    if (samples == null || samples.size() < 2) {
      throw new IllegalArgumentException("ShooterTable requires at least 2 calibration samples");
    }
    List<Sample> copy = new ArrayList<>(samples);
    copy.sort(Comparator.comparingDouble(Sample::distanceMeters));
    for (Sample s : copy) {
      if (!Double.isFinite(s.distanceMeters())
          || !Double.isFinite(s.topRpm())
          || !Double.isFinite(s.bottomRpm())
          || !Double.isFinite(s.hoodAngleRads())
          || !Double.isFinite(s.flightTimeSeconds())
          || s.flightTimeSeconds() <= 0.0) {
        throw new IllegalArgumentException("Invalid ShooterTable sample: " + s);
      }
    }
    this.sortedSamples = List.copyOf(copy);
    this.minDistanceMeters = copy.get(0).distanceMeters();
    this.maxDistanceMeters = copy.get(copy.size() - 1).distanceMeters();
  }

  /**
   * 3-variable interpolation over (distance, hoodAngle, shooterSpeed) ->
   * flightTime:
   * interpolates bracketed samples and iterates twice for moving-shot lead
   * compensation.
   */
  public ShotSolution calculateAimSolution(
      Pose2d robotPose,
      Translation2d targetFieldPos,
      ChassisVelocities fieldRelativeSpeeds,
      boolean enableMovingCompensation) {
    if (robotPose == null || targetFieldPos == null) {
      return ShotSolution.invalid("MISSING_POSE_OR_TARGET", 0.0, new Rotation2d());
    }

    Translation2d releasePos = robotPose.getTranslation()
        .plus(ShooterConfig.kReleaseOffsetRobotFrame.rotateBy(robotPose.getRotation()));

    Translation2d toTarget = targetFieldPos.minus(releasePos);
    double distance = toTarget.getNorm();
    Rotation2d aimYaw = toTarget.getAngle().orElse(robotPose.getRotation());

    if (distance < minDistanceMeters)
      return ShotSolution.invalid("TOO_CLOSE", distance, aimYaw);
    if (distance > maxDistanceMeters)
      return ShotSolution.invalid("OUT_OF_RANGE", distance, aimYaw);

    Sample best = interpolateShortestAirTime(distance);
    if (enableMovingCompensation && fieldRelativeSpeeds != null) {
      double tof = best.flightTimeSeconds();
      for (int i = 0; i < 2; i++) {
        Translation2d compensatedTarget = targetFieldPos.minus(new Translation2d(
            fieldRelativeSpeeds.vx * tof,
            fieldRelativeSpeeds.vy * tof));
        Translation2d delta = compensatedTarget.minus(releasePos);
        distance = delta.getNorm();
        aimYaw = delta.getAngle().orElse(aimYaw);
        if (distance < minDistanceMeters || distance > maxDistanceMeters) {
          return ShotSolution.invalid("LEAD_OUT_OF_RANGE", distance, aimYaw);
        }
        best = interpolateShortestAirTime(distance);
        tof = best.flightTimeSeconds();
      }
    }

    return new ShotSolution(
        true, "OK", distance,
        best.topRpm(), best.bottomRpm(), best.hoodAngleRads(), best.flightTimeSeconds(), aimYaw);
  }

  private Sample interpolateShortestAirTime(double distance) {
    int hi = 1;
    while (hi < sortedSamples.size() - 1 && sortedSamples.get(hi).distanceMeters() < distance) {
      hi++;
    }
    Sample a = sortedSamples.get(hi - 1);
    Sample b = sortedSamples.get(hi);
    double span = Math.max(1e-6, b.distanceMeters() - a.distanceMeters());
    double t = Math.max(0.0, Math.min(1.0, (distance - a.distanceMeters()) / span));

    double top = a.topRpm() + t * (b.topRpm() - a.topRpm());
    double bot = a.bottomRpm() + t * (b.bottomRpm() - a.bottomRpm());
    double hood = a.hoodAngleRads() + t * (b.hoodAngleRads() - a.hoodAngleRads());
    double tofA = a.flightTimeSeconds();
    double tofB = b.flightTimeSeconds();
    double tof = Math.min(tofA, tofB) + t * Math.abs(tofB - tofA);
    return new Sample(distance, top, bot, hood, tof);
  }
}