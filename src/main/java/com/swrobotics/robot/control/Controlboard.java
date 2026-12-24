
package com.swrobotics.robot.control;

import com.swrobotics.lib.field.FieldInfo;
import com.swrobotics.lib.net.NTBoolean;
import com.swrobotics.lib.net.NTEntry;
import com.swrobotics.lib.utils.MathUtil;
import com.swrobotics.robot.RobotContainer;
import com.swrobotics.robot.commands.drive.CharacterizeWheelsCommand;
import com.swrobotics.robot.commands.drive.DriveCommands;
import com.swrobotics.robot.commands.drive.PathfindCommands;
import com.swrobotics.robot.commands.mechanisms.ElevatorCommands;
import com.swrobotics.robot.commands.mechanisms.HorizontalSlideCommands;
import com.swrobotics.robot.commands.mechanisms.IntakeCommands;
import com.swrobotics.robot.commands.mechanisms.ShooterCommands;
import com.swrobotics.robot.commands.mechanisms.superstructureCommands.SuperstructureCommands;
import com.swrobotics.robot.commands.misc.RumblePatternCommands;
import com.swrobotics.robot.config.FieldConstants;
import com.swrobotics.robot.config.RobotConstants;
import com.swrobotics.robot.config.RobotConstants.RobotMode;
import com.swrobotics.robot.config.app.ModeResolver;
import com.swrobotics.robot.mechanisms.elevator.ElevatorSubsystem;
import com.swrobotics.robot.mechanisms.horizontalSlide.HorizontalSlideSubsystem;
import com.swrobotics.robot.mechanisms.superstructure.Superstructure;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StringSubscriber;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.Supplier;

// src/main/java/com/swrobotics/robot/control/Controlboard.java
// Driver bindings:
// - leftBumper(): X-Mode wheel lock (all wheels facing inward)
// - view() / menu(): Reset gyro heading
// - rightTrigger(): Intake | x(): Horizontal slide | b(): Snap to target | a(): Pathfind to pose
// Operator bindings:
// - dpadDown(): L1 | dpadLeft(): L2 | dpadUp(): L3 | dpadRight(): L4
// - menu(): ALT_L1 | view(): ALT_L2
// - rightTrigger(): Aim & Score | y(): Safe Stow
public final class Controlboard implements Mechanism {
  private static final NTEntry<Boolean> CHARACTERISE_WHEEL_RADIUS = new NTBoolean("Drive/Characterize Wheel Radius",
      false);
  private static final NTEntry<Boolean> TEST_CONTROLLER_ENABLED = new NTBoolean("TestController/Enabled",
      ModeResolver.getMode() != RobotMode.REAL);

  private final RobotContainer robot;
  public final CommandXboxController driver;
  public final CommandXboxController operator;
  public final CommandXboxController testController;
  private final DriveAccelFilter driveControlFilter;

  private NTCommandChooser testSlotAChooser;
  private NTCommandChooser testSlotBChooser;
  private NTCommandChooser testSlotXChooser;
  private NTCommandChooser testSlotYChooser;
  private NTCommandChooser testSlotLBChooser;
  private NTCommandChooser testSlotRBChooser;

  public Controlboard(RobotContainer robot) {
    this.robot = robot;
    driver = new CommandXboxController(RobotConstants.kDriverControllerPort);
    operator = new CommandXboxController(RobotConstants.kOperatorControllerPort);
    testController = new CommandXboxController(RobotConstants.kTestControllerPort);
    driveControlFilter = new DriveAccelFilter(RobotConstants.kDriveControlMaxAccel);

    configureControls();
    configureTestController();
    configureRumbles();
  }

  private void configureControls() {
    robot.drive.setDefaultCommand(DriveCommands.driveFieldRelative(
        robot.drive, this::getDriveTranslation, this::getDriveRotation));
    robot.elevator.setDefaultCommand(ElevatorCommands.holdCurrentGoal(robot.elevator));

    driver.view().or(driver.menu())
        .onTrue(Command.noRequirements(
            co -> robot.drive.resetRotation(new Rotation2d())).named("ResetGyro"));

    // Hold driver Left Bumper for X-mode wheel lock (all wheels facing inward)
    driver.leftBumper().whileTrue(robot.drive.commandXLock());

    driver.rightTrigger(0.25)
        .whileTrue(SuperstructureCommands.setGoal(robot.superstructure, Superstructure.Goal.INTAKE))
        .onFalse(SuperstructureCommands.setGoal(robot.superstructure, Superstructure.Goal.STOW));
    driver.x()
        .whileTrue(HorizontalSlideCommands.goToState(
            robot.slide, HorizontalSlideSubsystem.State.FULL_EXTENSION))
        .onFalse(HorizontalSlideCommands.goToState(
            robot.slide, HorizontalSlideSubsystem.State.RETRACTED));
    driver.b().whileTrue(DriveCommands.driveSnapToTarget(
        robot.drive,
        this::getDriveTranslation,
        () -> FieldConstants.kExampleScoringTargetBlue.getTranslation()
            .minus(robot.drive.getEstimatedPose().getTranslation())
            .getAngle()
            .orElseGet(() -> robot.drive.getEstimatedPose().getRotation())));

    // While held, pathfind to (2.5 m, 5.5 m) facing 0 deg; releasing cancels safely
    // back to driver control
    driver.a().whileTrue(PathfindCommands.goToPose(robot, 2.5, 5.5, 0.0));

    operator.rightTrigger(0.25)
        .whileTrue(SuperstructureCommands.aimAndScoreWhenReady(robot.superstructure));
    operator.rightBumper()
        .whileTrue(ShooterCommands.presetShot(
            robot.shooter, 3200.0, 3200.0, UnitConversions.degreesToRadians(48.0)));
    operator.leftTrigger(0.25)
        .whileTrue(SuperstructureCommands.setGoal(robot.superstructure, Superstructure.Goal.SCORE))
        .onFalse(SuperstructureCommands.setGoal(robot.superstructure, Superstructure.Goal.STOW));
    operator.leftBumper().whileTrue(IntakeCommands.eject(robot.intake));
    operator.y().onTrue(SuperstructureCommands.setGoal(robot.superstructure, Superstructure.Goal.STOW));

    operator.dpadDown()
        .onTrue(SuperstructureCommands.scoreAtLevel(
            robot.superstructure, ElevatorSubsystem.ElevatorGoal.L1));
    operator.dpadLeft()
        .onTrue(SuperstructureCommands.scoreAtLevel(
            robot.superstructure, ElevatorSubsystem.ElevatorGoal.L2));
    operator.dpadUp()
        .onTrue(SuperstructureCommands.scoreAtLevel(
            robot.superstructure, ElevatorSubsystem.ElevatorGoal.L3));
    operator.dpadRight()
        .onTrue(SuperstructureCommands.scoreAtLevel(
            robot.superstructure, ElevatorSubsystem.ElevatorGoal.L4));
    operator.menu()
        .onTrue(SuperstructureCommands.scoreAtLevel(
            robot.superstructure, ElevatorSubsystem.ElevatorGoal.ALT_L1));
    operator.view()
        .onTrue(SuperstructureCommands.scoreAtLevel(
            robot.superstructure, ElevatorSubsystem.ElevatorGoal.ALT_L2));

    new Trigger(CHARACTERISE_WHEEL_RADIUS::get)
        .whileTrue(CharacterizeWheelsCommand.create(robot.drive));
  }

  private void configureTestController() {
    Map<String, Supplier<Command>> catalog = buildAllTestableCommands();
    testSlotAChooser = new NTCommandChooser("TestController/Slot_A", catalog, "Superstructure: INTAKE");
    testSlotBChooser = new NTCommandChooser("TestController/Slot_B", catalog, "Superstructure: AIM & SCORE");
    testSlotXChooser = new NTCommandChooser("TestController/Slot_X", catalog, "Elevator: L2");
    testSlotYChooser = new NTCommandChooser("TestController/Slot_Y", catalog, "Superstructure: STOW");
    testSlotLBChooser = new NTCommandChooser("TestController/Slot_LB", catalog, "Elevator: HOME");
    testSlotRBChooser = new NTCommandChooser("TestController/Slot_RB", catalog, "Shooter: AUTO_AIM");

    Trigger testActive = new Trigger(() -> TEST_CONTROLLER_ENABLED.get() && testController.getHID().isConnected());
    testActive.and(testController.a()).whileTrue(deferredSelection("TestSlotA", testSlotAChooser));
    testActive.and(testController.b()).whileTrue(deferredSelection("TestSlotB", testSlotBChooser));
    testActive.and(testController.x()).whileTrue(deferredSelection("TestSlotX", testSlotXChooser));
    testActive.and(testController.y()).whileTrue(deferredSelection("TestSlotY", testSlotYChooser));
    testActive.and(testController.leftBumper()).whileTrue(deferredSelection("TestSlotLB", testSlotLBChooser));
    testActive.and(testController.rightBumper()).whileTrue(deferredSelection("TestSlotRB", testSlotRBChooser));
  }

  private Map<String, Supplier<Command>> buildAllTestableCommands() {
    Map<String, Supplier<Command>> map = new LinkedHashMap<>();
    map.put("None", Controlboard::noneCommand);
    map.put("Drive: X-LOCK", () -> robot.drive.commandXLock());
    map.put("Superstructure: STOW",
        () -> SuperstructureCommands.setGoal(robot.superstructure, Superstructure.Goal.STOW));
    map.put("Superstructure: INTAKE",
        () -> SuperstructureCommands.setGoal(robot.superstructure, Superstructure.Goal.INTAKE));
    map.put("Superstructure: AIM & SCORE",
        () -> SuperstructureCommands.aimAndScoreWhenReady(robot.superstructure));
    map.put("Elevator: HOME", () -> ElevatorCommands.homeAtBottom(robot.elevator));
    map.put("Elevator: L1", () -> ElevatorCommands.goToGoal(robot.elevator, ElevatorSubsystem.ElevatorGoal.L1));
    map.put("Elevator: L2", () -> ElevatorCommands.goToGoal(robot.elevator, ElevatorSubsystem.ElevatorGoal.L2));
    map.put("Elevator: L3", () -> ElevatorCommands.goToGoal(robot.elevator, ElevatorSubsystem.ElevatorGoal.L3));
    map.put("Elevator: L4", () -> ElevatorCommands.goToGoal(robot.elevator, ElevatorSubsystem.ElevatorGoal.L4));
    map.put("Shooter: AUTO_AIM", () -> ShooterCommands.autoAim(robot.shooter));
    return map;
  }

  private static Command noneCommand() {
    return Command.noRequirements(coroutine -> {
    }).named("None");
  }

  private static Command deferredSelection(String name, NTCommandChooser chooser) {
    return Command.noRequirements(coroutine -> coroutine.await(chooser.getSelectedCommand()))
        .named(name);
  }

  private Translation2d getDriveTranslation() {
    return getStickTranslation(driver);
  }

  private double getDriveRotation() {
    return getStickRotation(driver);
  }

  private Translation2d getStickTranslation(CommandXboxController controller) {
    Translation2d left = MathUtil.deadband2d(
        new Translation2d(controller.getLeftX(), controller.getLeftY()), RobotConstants.kDeadband);
    double mag = left.getNorm();
    double pMag = MathUtil.powerWithSign(mag, RobotConstants.kDriveControlDrivePower);
    if (mag == 0 || pMag == 0) {
      return new Translation2d();
    }
    double speed = driveControlFilter.calculate(pMag * RobotConstants.kDriveMaxAchievableSpeed);
    return new Translation2d(-left.getY(), -left.getX()).div(mag).times(speed)
        .rotateBy(FieldInfo.getAllianceForwardAngle());
  }

  private double getStickRotation(CommandXboxController controller) {
    double rx = MathUtil.deadband(controller.getRightX(), RobotConstants.kDeadband);
    return UnitConversions.rotationsToRadians(
        MathUtil.powerWithSign(-rx, RobotConstants.kDriveControlTurnPower)
            * RobotConstants.kDriveControlMaxTurnSpeed);
  }

  private void configureRumbles() {
    new Trigger(robot.intake::hasGamePiece).onTrue(RumblePatternCommands.Rumble(driver, 1));
  }

  /**
   * Standard NT4 String Chooser (renders as a dropdown in Elastic, Glass, and
   * AdvantageScope).
   */
  private static final class NTCommandChooser {
    private final Map<String, Supplier<Command>> options;
    private final String defaultKey;
    private final StringSubscriber selectedSub;
    private final StringPublisher activePub;
    @SuppressWarnings("unused")
    private final StringPublisher typePub;
    @SuppressWarnings("unused")
    private final StringPublisher defaultPub;
    @SuppressWarnings("unused")
    private final StringArrayPublisher optionsPub;

    NTCommandChooser(String path, Map<String, Supplier<Command>> options, String defaultKey) {
      this.options = options;
      this.defaultKey = defaultKey;
      NetworkTable table = NetworkTableInstance.getDefault().getTable(path);
      this.typePub = table.getStringTopic(".type").publish();
      this.typePub.set("String Chooser");
      this.optionsPub = table.getStringArrayTopic("options").publish();
      this.optionsPub.set(options.keySet().toArray(new String[0]));
      this.defaultPub = table.getStringTopic("default").publish();
      this.defaultPub.set(defaultKey);
      this.activePub = table.getStringTopic("active").publish();
      this.activePub.set(defaultKey);
      this.selectedSub = table.getStringTopic("selected").subscribe(defaultKey);
    }

    Command getSelectedCommand() {
      String key = selectedSub.get(defaultKey);
      if (!options.containsKey(key)) {
        key = defaultKey;
      }
      activePub.set(key);
      Supplier<Command> supplier = options.get(key);
      return supplier != null ? supplier.get() : noneCommand();
    }
  }
}