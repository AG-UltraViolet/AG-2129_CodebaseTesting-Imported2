package com.swrobotics.robot.logging;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.littletonrobotics.junction.Logger;

/**
 * Centralized AdvantageKit 2D/3D robot pose telemetry helper (zero SmartDashboard usage).
 */
public final class RobotView {
    private RobotView() {}

    public static void recordRobotPose(Pose2d estimatedPose, Pose3d... mechanismPoses) {
        Logger.recordOutput("Odometry/Robot2d", estimatedPose);
        Logger.recordOutput("Odometry/Robot3d", new Pose3d(estimatedPose));
        if (mechanismPoses != null && mechanismPoses.length > 0) {
            Logger.recordOutput("Mechanism3d/Components", mechanismPoses);
        }
    }
}