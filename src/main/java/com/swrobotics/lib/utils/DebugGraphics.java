// src/main/java/com/swrobotics/lib/utils/DebugGraphics.java
package com.swrobotics.lib.utils;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

import java.util.List;

/**
 * VERY inefficient way to draw arbitrary lines to a Mechanism2d. Should only
 * be used in simulation as it causes issues with most dashboards.
 */
public final class DebugGraphics {
  private final String name;
  private final Mechanism2d mechanism;
  private int rootIdx;

  /**
   * Creates a new DebugGraphics and publishes it via WPILib Telemetry.
   *
   * @param name name of the item in Telemetry
   * @param w    width of the canvas
   * @param h    height of the canvas
   */
  public DebugGraphics(String name, double w, double h) {
    this.name = name;
    this.mechanism = new Mechanism2d(w, h);
    Telemetry.log(name, mechanism);
    this.rootIdx = 0;
  }

  private String formatAlpha(int i) {
    return String.format("%04d", i);
  }

  /**
   * Plots a sequence of lines onto the canvas.
   *
   * @param positions Points in the line strip.
   * @param color     color to draw the lines
   */
  public void plotLines(List<Translation2d> positions, Color color) {
    Translation2d first = positions.get(0);
    MechanismRoot2d root = mechanism.getRoot("root" + formatAlpha(rootIdx++), first.getX(), first.getY());

    Color8Bit color8Bit = new Color8Bit(color);

    Translation2d prev = first;
    MechanismLigament2d prevLigament = null;
    double prevAngle = 0;
    for (int i = 1; i < positions.size(); i++) {
      Translation2d pos = positions.get(i);

      double dx = pos.getX() - prev.getX();
      double dy = pos.getY() - prev.getY();
      double angle = Math.toDegrees(Math.atan2(dy, dx));
      double length = Math.hypot(dx, dy);

      MechanismLigament2d ligament2d = new MechanismLigament2d(
          "line" + i, length, angle - prevAngle, 2, color8Bit);
      if (prevLigament == null) {
        root.append(ligament2d);
      } else {
        prevLigament.append(ligament2d);
      }

      prevLigament = ligament2d;
      prev = pos;
      prevAngle = angle;
    }
    Telemetry.log(name, mechanism);
  }
}