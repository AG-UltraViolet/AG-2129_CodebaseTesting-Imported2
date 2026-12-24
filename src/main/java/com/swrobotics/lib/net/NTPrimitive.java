// src/main/java/com/swrobotics/lib/net/NTPrimitive.java
package com.swrobotics.lib.net;

import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableEvent;
import org.wpilib.networktables.NetworkTableInstance;

import java.util.EnumSet;
import java.util.Objects;

/**
 * Represents one data entry in NetworkTables.
 *
 * @param <T> data type
 */
public abstract class NTPrimitive<T> extends NTEntry<T> {
  protected final NetworkTableEntry entry;
  private final T defaultVal;

  /**
   * Creates a new entry with a specified path. The path can be split using the
   * '/' character to
   * organize entries into groups.
   *
   * <p>
   * NOTE: This entry is persistent by default.
   *
   * @param path path
   */
  public NTPrimitive(String path, T defaultVal) {
    this.defaultVal = defaultVal;

    NetworkTableInstance inst = NetworkTableInstance.getDefault();
    NetworkTable table = inst.getTable("");
    String[] parts = path.split("/");
    for (int i = 0; i < parts.length - 1; i++) {
      table = table.getSubTable(parts[i]);
    }
    entry = table.getEntry(parts[parts.length - 1]);

    // Ensure entry actually exists so it is editable
    if (!entry.exists())
      set(defaultVal);
  }

  @Override
  public NTEntry<T> setPersistent() {
    entry.setPersistent();

    // Notify if we forgot to update default in code
    if (!Objects.equals(defaultVal, get()))
      DriverStationErrors.reportWarning("NT value differs from default: " + entry.getName(), false);

    return this;
  }

  @Override
  public void registerChangeListeners(Runnable fireFn) {
    NetworkTableInstance.getDefault()
        .addListener(
            entry,
            // UNVERIFIED: confirm exact enum constant via autocomplete on
            // NetworkTableEvent.Kind.
            EnumSet.of(NetworkTableEvent.Kind.VALUE_ALL),
            (event) -> fireFn.run());
  }
}