package com.swrobotics.lib.utils;

import org.wpilib.math.geometry.Pose3d;

@FunctionalInterface
public interface Transformation3d {
    Pose3d transform(Pose3d pose);
}
