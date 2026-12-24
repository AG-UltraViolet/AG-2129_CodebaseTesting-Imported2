package com.swrobotics.lib.pathfinding;

import org.wpilib.math.geometry.Translation2d;

import java.util.List;

public record PathResult(int goalIndex, List<Translation2d> bezierPoints) {
}
