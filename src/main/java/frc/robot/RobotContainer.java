// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

import frc.robot.Constants.Subsystems;
import frc.robot.autos.AutoRoutines;
import frc.robot.calibration.Calibration;
import frc.robot.commands.DriveCommands;
import frc.robot.ds.DriverFeedback;
import frc.robot.ds.DsStatus;
import frc.robot.ds.FeedbackLogic;
import frc.robot.ds.MatchOptions;
import frc.robot.lib.commands.AlwaysLoop;
import frc.robot.lib.commands.OpModeBindings;
import frc.robot.lib.util.AlertPublisher;
import frc.robot.sim.FuelSim;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake.IntakeRack;
import frc.robot.subsystems.intake.IntakeRoller;
import frc.robot.subsystems.shooter.Feeder;
import frc.robot.subsystems.shooter.Flywheel;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.Turret;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.vision.Vision;

/**
 * Builds the robot: mechanisms, autos, calibration, and the Driver Station features (match
 * options, driver feedback, status lines). The opmodes (frc.robot.opmodes) bind the controls.
 *
 * <p>Driver gamepad (port 0), in the teleop and calibration opmodes:
 * <ul>
 *   <li>Left stick: drive (field-centric). Right stick X: turn. The robot holds its heading while
 *       the right stick is released.
 *   <li>Right bumper (hold): face our hub while driving.
 *   <li>D-pad (hold): turn to 0, 90, 180 or 270 degrees, seen from the driver.
 *   <li>B (hold): X-lock the wheels.
 *   <li>Start: "the robot faces away from me now" (resets the heading).
 *   <li>Right trigger (hold): shoot. The turret always tracks the target; the balls are fed only
 *       when the flywheel, hood and turret are ready. Y (hold): eject.
 *   <li>Left trigger (hold): extend the intake and run the rollers; on release the rollers stop and
 *       the rack stays out. A: retract the intake.
 * </ul>
 *
 * <p>Driver gamepad while disabled: D-pad up/down/left/right sets the Match Options on the DS
 * display ({@link MatchOptions}).
 *
 * <p>Test gamepad (port 2): the calibration procedures, each a Utility opmode on the DS
 * ({@link Calibration}). Drive SysId is one of them.
 */
public class RobotContainer {
    private final CommandGamepad m_driver = new CommandGamepad(0);
    private final CommandGamepad m_test = new CommandGamepad(2);

    private final Drive m_drive = Subsystems.m_drive;
    @SuppressWarnings("unused") // runs in its periodic()
    private final Vision m_vision = new Vision(m_drive);
    private final IntakeRack m_intakeRack = new IntakeRack();
    private final IntakeRoller m_intakeRoller = new IntakeRoller();
    private final Turret m_turret = new Turret();
    private final Hood m_hood = new Hood();
    private final Flywheel m_flywheel = new Flywheel();
    private final Feeder m_feeder = new Feeder();
    private final Superstructure m_superstructure =
        new Superstructure(m_drive, m_turret, m_hood, m_flywheel, m_feeder, m_intakeRoller, m_intakeRack);
    private final AutoRoutines m_autos = new AutoRoutines(m_drive, m_intakeRack, m_intakeRoller, m_superstructure);
    private final Calibration m_calibration = new Calibration(m_test, m_drive, m_turret, m_hood, m_flywheel, m_feeder,
        m_intakeRack, m_superstructure);
    /** Simulator only: the balls on the field (null on the robot). */
    private final FuelSim m_fuelSim = RobotBase.isSimulation() && m_drive.getSim() != null
        ? new FuelSim(m_drive, m_intakeRack, m_intakeRoller, m_feeder, m_flywheel, m_hood, m_turret)
        : null;

    /** Fallback for the first robot test of the closed-loop drive gains. */
    private final TunableBoolean m_openLoopTeleop = Tunables.addBoolean("Drive/Open loop teleop", false);

    private final MatchOptions m_matchOptions;
    private final DriverFeedback m_feedback;
    private final DsStatus m_dsStatus;

    public RobotContainer() {
        // One deadband, in JoystickShaping. The Gamepad's own 0.1 deadband would come first and
        // then ours, so the stick would feel dead for longer than either value says.
        var gamepad = m_driver.getGamepad();
        gamepad.setLeftXDeadband(0);
        gamepad.setLeftYDeadband(0);
        gamepad.setRightXDeadband(0);

        // The teleop drive runs whenever nothing else holds the drive (in every mode, as in
        // Commands v2; an auto holds the drive for its whole run).
        m_drive.setDefaultCommand(DriveCommands.teleop(
            m_drive, m_driver::getLeftY, m_driver::getLeftX, m_driver::getRightX, m_openLoopTeleop));

        m_matchOptions = new MatchOptions(gamepad);
        m_autos.setOptions(m_matchOptions::autoDelay, m_matchOptions::shootTime);
        m_superstructure.setShootOnTheMoveSource(m_matchOptions::shootOnTheMove);
        m_feedback = new DriverFeedback(gamepad, () -> new FeedbackLogic.Inputs(
            RobotState.isEnabled(), m_drive.hasFieldPose(), m_driver.rightTrigger().getAsBoolean(),
            m_superstructure.isReady(), m_superstructure.isTrenchAlert()));
        m_dsStatus = new DsStatus(this::status, this::calibrationLines);

        configureDashboard();
    }

    /**
     * The driver's controls, for an opmode: they work while that opmode is picked, and end with
     * it. (Commands v2 bound them once, for every mode.)
     */
    public void bindDriver(OpModeBindings b) {
        b.whileTrue(m_driver.rightBumper(), DriveCommands.faceHub(m_drive, m_driver::getLeftY, m_driver::getLeftX));
        b.whileTrue(m_driver.dpadUp(), DriveCommands.snapTo(m_drive, m_driver::getLeftY, m_driver::getLeftX, Rotation2d.fromDegrees(0)));
        b.whileTrue(m_driver.dpadLeft(), DriveCommands.snapTo(m_drive, m_driver::getLeftY, m_driver::getLeftX, Rotation2d.fromDegrees(90)));
        b.whileTrue(m_driver.dpadDown(), DriveCommands.snapTo(m_drive, m_driver::getLeftY, m_driver::getLeftX, Rotation2d.fromDegrees(180)));
        b.whileTrue(m_driver.dpadRight(), DriveCommands.snapTo(m_drive, m_driver::getLeftY, m_driver::getLeftX, Rotation2d.fromDegrees(270)));
        // X: hold square to the field (the nearest 90 degrees when pressed), still driving.
        b.whileTrue(m_driver.faceLeft(), DriveCommands.snapToNearestQuarterTurn(m_drive, m_driver::getLeftY, m_driver::getLeftX));
        b.whileTrue(m_driver.faceRight(), DriveCommands.xLock(m_drive));
        // Start: works while disabled too (Commands v2: ignoringDisable).
        b.onPressAlways(m_driver.start(), () -> DriveCommands.resetHeadingNow(m_drive));

        // Intake: hold the trigger to extend and run the rollers in. On release the rollers stop
        // and the rack stays out. A retracts (and stops the rollers, if the trigger is held).
        b.whileTrue(m_driver.leftTrigger(), Command.sequence(m_intakeRack.extend(), m_intakeRoller.runIn()).named("Intake"));
        b.onTrue(m_driver.faceDown(), m_intakeRack.retract());

        // Shooter: the turret always tracks the target. Hold the right trigger to shoot (the balls
        // go only when the shot is ready). Hold Y to eject everything.
        b.whileTrue(m_driver.rightTrigger(), m_superstructure.shoot());
        b.whileTrue(m_driver.faceUp(), m_superstructure.eject());
    }

    private void configureDashboard() {
        if (RobotBase.isSimulation() && m_drive.getSim() != null) {
            AlwaysLoop.dashboardButton("Sim/Kick Pose", m_drive.getSim()::kickPose);
            AlwaysLoop.dashboardButton("Sim/Reset Fuel", m_fuelSim::reset);
            m_drive.getSim().setRobotHeight(m_intakeRack::getPosition, m_hood::getAngleDeg);
        }
    }

    private DsStatus.Status status() {
        var alerts = AlertPublisher.activeAll();
        String intake = m_intakeRack.isPacking() ? "packing" : m_intakeRack.isExtended() ? "out" : "not out";
        return new DsStatus.Status(m_drive.hasFieldPose(), m_superstructure.blockedBy(), m_superstructure.isReady(),
            intake, alerts.size(), alerts.isEmpty() ? "" : alerts.get(0));
    }

    private DsStatus.CalibrationLines calibrationLines() {
        var p = m_calibration.selected();
        if (p == null) {
            return null;
        }
        String[] readings = new String[4];
        for (int i = 0; i < 4; i++) {
            readings[i] = p.reading(i);
        }
        return new DsStatus.CalibrationLines(p.name(), p.step(), p.instructions(), readings, m_calibration.message());
    }

    public AutoRoutines getAutos() {
        return m_autos;
    }

    /** Call every loop, after the scheduler. */
    public void periodic() {
        m_autos.periodic();
        m_calibration.periodic();
        m_matchOptions.update(RobotState.isDisabled());
        m_feedback.update();
        m_dsStatus.update();
    }

    public Drive getDrive() {
        return m_drive;
    }

    public MatchOptions getMatchOptions() {
        return m_matchOptions;
    }

    public Calibration getCalibration() {
        return m_calibration;
    }

    public IntakeRack getIntakeRack() {
        return m_intakeRack;
    }

    public Superstructure getSuperstructure() {
        return m_superstructure;
    }

    public Feeder getFeeder() {
        return m_feeder;
    }

    public Flywheel getFlywheel() {
        return m_flywheel;
    }

    public Turret getTurret() {
        return m_turret;
    }

    public Hood getHood() {
        return m_hood;
    }

    public IntakeRoller getIntakeRoller() {
        return m_intakeRoller;
    }

    public Vision getVision() {
        return m_vision;
    }

    /** Simulator only: the fuel (null on the robot). */
    public FuelSim getFuelSim() {
        return m_fuelSim;
    }

}
