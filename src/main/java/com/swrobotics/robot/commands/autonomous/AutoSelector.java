// src/main/java/com/swrobotics/robot/commands/autonomous/AutoSelector.java
package com.swrobotics.robot.commands.autonomous;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;

import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.wpilib.command3.Command;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

public class AutoSelector {
  private final LoggedDashboardChooser<Command> autoChooser;
  private final LoggedDashboardChooser<Double> delayChooser;

  private record AutoEntry(String name, Command cmd) {
  }

  public AutoSelector() {
    autoChooser = new LoggedDashboardChooser<>("Auto Selector");
    autoChooser.addDefaultOption("None", noneCommand());

    List<AutoEntry> autos = buildPathPlannerAutos();
    autos.sort(Comparator.comparing(AutoEntry::name, String.CASE_INSENSITIVE_ORDER));
    for (AutoEntry auto : autos) {
      autoChooser.addOption(auto.name(), auto.cmd());
    }

    delayChooser = new LoggedDashboardChooser<>("Auto Delay");
    delayChooser.addDefaultOption("None (0.0s)", 0.0);
    for (int i = 1; i <= 20; i++) {
      double time = i / 2.0;
      delayChooser.addOption(time + " seconds", time);
    }
  }

  private static Command noneCommand() {
    return Command.noRequirements(co -> {
    }).named("None");
  }

  private static List<AutoEntry> buildPathPlannerAutos() {
    if (!AutoBuilder.isConfigured()) {
      throw new RuntimeException("AutoBuilder must be configured before AutoSelector");
    }

    List<String> autoNames = AutoBuilder.getAllAutoNames();
    List<AutoEntry> entries = new ArrayList<>();
    for (String autoName : autoNames) {
      entries.add(new AutoEntry(autoName, new PathPlannerAuto(autoName)));
    }
    return entries;
  }

  public double getAutoDelay() {
    Double selected = delayChooser.get();
    return selected != null ? selected : 0.0;
  }

  public Command getCommand() {
    Command selectedAuto = autoChooser.get();
    return selectedAuto != null ? selectedAuto : noneCommand();
  }
}