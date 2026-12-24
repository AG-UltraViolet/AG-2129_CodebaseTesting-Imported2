// src/main/java/com/swrobotics/robot/commands/PlaySongCommand.java
package com.swrobotics.robot.commands.misc;

import org.wpilib.command3.Command;
import org.wpilib.driverstation.RobotState;

import com.swrobotics.robot.mechanisms.music.MusicSubsystem;

/** Command factory to play a song using the robot's motors while disabled. */
public final class PlaySongCommand {
  private PlaySongCommand() {
  }

  public static Command create(MusicSubsystem music, String song) {
    return music.run(coroutine -> {
      try {
        music.beginSong(song);
        while (!RobotState.isEnabled() && music.isSongPlaying()) {
          coroutine.yield();
        }
      } finally {
        music.endSong();
      }
    })
        // UNVERIFIED: check autocomplete on NeedsNameBuilderStage (e.g.
        // .whenDisabled(...) or .ignoringDisable(true))
        // so this command can run while the robot is disabled.
        .named("PlaySong");
  }
}