package com.swrobotics.robot.config;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.UnitConversions;

import java.util.ArrayList;
import java.util.List;

import com.swrobotics.lib.pathfinding.Circle;
import com.swrobotics.lib.pathfinding.Obstacle;
import com.swrobotics.lib.pathfinding.PathEnvironment;

public final class PathEnvironments {
    public static final PathEnvironment kField;
    public static final PathEnvironment kFieldWithAutoGamePieces;

    static {
        List<Obstacle> fieldObstacles = Obstacle.loadObstaclesFromJson(RobotConstants.kPathfindingJson);

        final double blueX = UnitConversions.inchesToMeters(48);
        final double redX = 17.548 - blueX;
        final double y1 = 4.026 - UnitConversions.inchesToMeters(72);
        final double y2 = 4.026;
        final double y3 = 4.026 + UnitConversions.inchesToMeters(72);
        final double rad = UnitConversions.inchesToMeters(16) / 2;
        List<Obstacle> withAutoPieces = new ArrayList<>(fieldObstacles);
        withAutoPieces.add(new Circle(new Translation2d(blueX, y1), rad));
        withAutoPieces.add(new Circle(new Translation2d(blueX, y2), rad));
        withAutoPieces.add(new Circle(new Translation2d(blueX, y3), rad));
        withAutoPieces.add(new Circle(new Translation2d(redX, y1), rad));
        withAutoPieces.add(new Circle(new Translation2d(redX, y2), rad));
        withAutoPieces.add(new Circle(new Translation2d(redX, y3), rad));

        double avoidanceRadius = RobotConstants.kRobotRadius + RobotConstants.kPathfindingTolerance;
        kField = new PathEnvironment(fieldObstacles, avoidanceRadius);
        kFieldWithAutoGamePieces = new PathEnvironment(withAutoPieces, avoidanceRadius);
    }
}
