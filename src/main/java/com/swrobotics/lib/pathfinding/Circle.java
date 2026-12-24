// src/main/java/com/swrobotics/lib/pathfinding/Circle.java
package com.swrobotics.lib.pathfinding;

import org.wpilib.math.geometry.Translation2d;

/** Circular pathfinding obstacle. */
public final class Circle extends Obstacle {
  private final Translation2d center;
  private final double radius;

  /**
   * @param center center point of the circle
   * @param radius radius of the circle
   */
  public Circle(Translation2d center, double radius) {
    this.center = center;
    this.radius = radius;
  }

  public Translation2d getCenter() {
    return center;
  }

  public double getRadius() {
    return radius;
  }

  @Override
  void addToJNIObstacleList(long obsHandle) {
    PathfindingJNI.addCircle(obsHandle, center.getX(), center.getY(), radius);
  }

  @Override
  public String toString() {
    return "Circle{" +
        "center=" + center +
        ", radius=" + radius +
        '}';
  }
}