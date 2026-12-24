// src/main/java/com/swrobotics/lib/pathfinding/Rectangle.java
package com.swrobotics.lib.pathfinding;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** Rectangular pathfinding obstacle. */
public final class Rectangle extends Obstacle {
  private final Translation2d center;
  private final Translation2d size;
  private final double rotation;

  /**
   * @param center   center point of the rectangle
   * @param size     size of the rectangle, as (width, height)
   * @param rotation counterclockwise rotation of the rectangle about its center
   *                 in radians
   */
  public Rectangle(Translation2d center, Translation2d size, double rotation) {
    this.center = center;
    this.size = size;
    this.rotation = rotation;
  }

  public Translation2d getCenter() {
    return center;
  }

  public Translation2d getSize() {
    return size;
  }

  public double getRotation() {
    return rotation;
  }

  /**
   * Creates a polygon obstacle representing the same shape.
   *
   * @return matching polygon with vertices at the rectangle's corners
   */
  public Polygon asPolygon() {
    double halfW = size.getX() / 2;
    double halfH = size.getY() / 2;

    Rotation2d rotation = Rotation2d.fromRadians(this.rotation);

    Translation2d[] vertices = {
        center.plus(new Translation2d(-halfW, -halfH).rotateBy(rotation)),
        center.plus(new Translation2d(halfW, -halfH).rotateBy(rotation)),
        center.plus(new Translation2d(halfW, halfH).rotateBy(rotation)),
        center.plus(new Translation2d(-halfW, halfH).rotateBy(rotation))
    };
    return new Polygon(vertices);
  }

  @Override
  void addToJNIObstacleList(long obsHandle) {
    asPolygon().addToJNIObstacleList(obsHandle);
  }

  @Override
  public String toString() {
    return "Rectangle{" +
        "center=" + center +
        ", size=" + size +
        ", rotation=" + rotation +
        '}';
  }
}