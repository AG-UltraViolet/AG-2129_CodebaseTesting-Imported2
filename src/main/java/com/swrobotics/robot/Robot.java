// src/main/java/com/swrobotics/robot/Robot.java
package com.swrobotics.robot;

import com.swrobotics.robot.config.app.ModeResolver;
import com.swrobotics.robot.config.RobotConstants.RobotMode;
import com.swrobotics.robot.logging.Logging;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Threads;
import org.wpilib.system.Timer;

import java.util.Queue;
import java.util.concurrent.ConcurrentLinkedQueue;

import static org.wpilib.units.Units.Seconds;

// Temporary shim until AdvantageKit 2027 provides LoggedRobot on the classpath.
public final class Robot extends RobotBase {
  private static final Queue<Runnable> mainThreadOperations = new ConcurrentLinkedQueue<>();

  public static void runOnMainThread(Runnable runnable) {
    mainThreadOperations.add(runnable);
  }

  private Command autonomousCommand;
  private RobotContainer robotContainer;

  @SuppressWarnings("deprecation")
  public void robotInit() {
    // Boost thread priority for RT loop stability
    Threads.setCurrentThreadPriority(99);

    // 1. Initialize AdvantageKit once 2027 artifacts are present
    Logging.initialize();

    // 2. Instantiate mechanisms and commands
    robotContainer = new RobotContainer();
  }

  public void robotPeriodic() {
    // Deterministic Loop: Inputs -> Process -> Schedule -> Outputs -> Log
    Scheduler.getDefault().run();
    robotContainer.updateVisualization();
    Runnable r;
    while ((r = mainThreadOperations.poll()) != null) {
      r.run();
    }
  }

  public void autonomousStart() {
    if (autonomousCommand != null) {
      Scheduler.getDefault().cancel(autonomousCommand);
      System.out.println("Canceled the current auto command");
    }

    Command selectedAuto = robotContainer.getAutonomousCommand();
    if (selectedAuto == null) {
      autonomousCommand = null;
      return;
    }

    double delay = robotContainer.getAutoDelay();
    double startTimestamp = Timer.getTimestamp();

    Command wrappedAuto = Command.noRequirements(coroutine -> {
      boolean completedNormally = false;
      try {
        if (delay > 0.0) {
          Timer delayTimer = new Timer();
          delayTimer.restart();
          while (!delayTimer.hasElapsed(delay)) {
            coroutine.yield();
          }
        }
        coroutine.await(selectedAuto);
        completedNormally = true;
      } finally {
        if (!completedNormally) {
          DriverStationErrors.reportWarning("Auto command ended early", false);
        }
        System.out.println(
            "Auto command took " + (Timer.getTimestamp() - startTimestamp) + " seconds");
      }
    }).named("AutonomousWrapper");

    if (ModeResolver.getMode() == RobotMode.SIM) {
      wrappedAuto = wrappedAuto.withTimeout(Seconds.of(15));
    }

    autonomousCommand = wrappedAuto;
    Scheduler.getDefault().schedule(autonomousCommand);
  }

  public void autonomousEnd() {
    if (autonomousCommand != null) {
      Scheduler.getDefault().cancel(autonomousCommand);
    }
  }

  public void disabledStart() {
    robotContainer.disabledStart();
  }

  public void simulationPeriodic() {
  }

  public void disabledPeriodic() {
  }

  public void autonomousPeriodic() {
  }

  public void teleopPeriodic() {
  }

  public void utilityPeriodic() {
  }

  @Override
  public void startCompetition() {
    robotInit();
    while (true) {
      robotPeriodic();
      Timer.delay(0.02);
    }
  }

  @Override
  public void endCompetition() {
  }
}