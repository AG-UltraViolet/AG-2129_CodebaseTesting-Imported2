package com.swrobotics.robot.config;

import com.swrobotics.lib.net.NTDouble;
import com.swrobotics.lib.net.NTEntry;

import org.wpilib.math.util.UnitConversions;

public final class RobotConstants {
    public static final double kLoopPeriodSeconds = 0.02;
    public static final double kNominalVoltage = 12.0;
    public static final boolean kTuningAllowed = true; // Set to false for comp
    
public enum RobotMode { REAL, SIM, LOG }
public static final RobotMode kCurrentMode = RobotMode.SIM; //TODO: Change to REAL on robot, LOG for desktop replay

    // Robot dimensions
    public static final double kFrameLength = UnitConversions.inchesToMeters(27.25); // m
    public static final double kFrameWidth = UnitConversions.inchesToMeters(27.25); // m
    public static final double kRobotRadius = Math.hypot(kFrameLength / 2, kFrameWidth / 2);

    public static final double kRobotMass = UnitConversions.lbsToKilograms(135); 
    // Approximation of robot as uniform cuboid
    // See https://sleipnirgroup.github.io/Choreo/usage/estimating-moi/
    public static final double kRobotMOI = 1.0/12.0 * kRobotMass * (kFrameLength*kFrameLength + kFrameWidth*kFrameWidth);

    
    // Controls
    public static final int kDriverControllerPort = 0;
    public static final int kOperatorControllerPort = 1;
    public static final int kTestControllerPort = 2;

    public static final double kDeadband = 0.15;
    public static final double kTriggerThreshold = 0.3;

    // Pathfinding
    public static final String kPathfindingJson = "2026_field.json";
    public static final double kPathfindingTolerance = 0.2; // m


    // Drive
    public static final double kDriveControlMaxAccel = 3.5; // m/s^2
    public static final double kDriveControlMaxTurnSpeed = 1; // rot/s
    public static final double kDriveControlDrivePower = 2; // Exponent input is raised to
    public static final double kDriveControlTurnPower = 2;
    public static final double kAutoDriveKp = 4;
    public static final double kAutoDriveKd = 0;
    public static final NTEntry<Double> kAutoTurnKp = new NTDouble("Drive/Auto/Turn PID/kP", 5).setPersistent();
    public static final NTEntry<Double> kAutoTurnKd = new NTDouble("Drive/Auto/Turn PID/kD", 0).setPersistent();

    public static final NTEntry<Double> kSnapMaxSpeed = new NTDouble("Drive/Snap/Max Speed (meters per sec)", 10).setPersistent();
    public static final NTEntry<Double> kSnapMaxTurnSpeed = new NTDouble("Drive/Snap/Max Turn Speed (rot per sec)", 3.5).setPersistent();
    public static final NTEntry<Double> kSnapMaxTurnAccel = new NTDouble("Drive/Snap/Max Turn Accel (rads per sec^2)", 4*Math.PI).setPersistent();
    public static final NTEntry<Double> kSnapDriveKp = new NTDouble("Drive/Snap/Drive kP", 2).setPersistent();
    public static final NTEntry<Double> kSnapDriveKd = new NTDouble("Drive/Snap/Drive kD", 0.2).setPersistent();
    public static final NTEntry<Double> kSnapTurnKp = new NTDouble("Drive/Snap/Turn kP", 4).setPersistent();
    public static final NTEntry<Double> kSnapTurnKd = new NTDouble("Drive/Snap/Turn kD", 0).setPersistent();
    public static final NTEntry<Double> kSnapXYDeadzone = new NTDouble("Drive/Snap/XY Deadzone (m)", 0.005).setPersistent();
    public static final NTEntry<Double> kSnapThetaDeadzone = new NTDouble("Drive/Snap/Theta Deadzone (deg)", 0.2).setPersistent();

    
        public static final double kDriveMaxAchievableSpeed = UnitConversions.feetToMeters(18.9); // m/s  TODO: Measure

}