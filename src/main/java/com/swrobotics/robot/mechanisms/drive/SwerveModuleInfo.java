package com.swrobotics.robot.mechanisms.drive;

import com.swrobotics.lib.net.NTEntry;
import com.swrobotics.robot.config.IOAllocation;
import org.wpilib.math.geometry.Translation2d;

public record SwerveModuleInfo(
    String canBus,
    int driveId, int turnId, int encoderId,
    Translation2d position,
    NTEntry<Double> offset,
    String name) {
  public SwerveModuleInfo(IOAllocation.SwerveIDs ids, double x, double y, NTEntry<Double> offset, String name) {
    this(
        ids.drive.bus(),
        ids.drive.id(), ids.turn.id(), ids.encoder.id(),
        new Translation2d(x, y),
        offset,
        name);
  }
}
