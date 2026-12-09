// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.MatchState;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.DriverStationDisplay;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.net.WebServer;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.Filesystem;
import org.wpilib.telemetry.Telemetry;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.SignalLogger;

import frc.robot.Constants.Subsystems;
import frc.robot.calibration.Calibration;
import frc.robot.constants.CanIds;
import frc.robot.health.HealthMonitor;
import frc.robot.lib.util.AlertPublisher;
import frc.robot.subsystems.intake.IntakeConstants;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.sim.SimCalibrationTest;
import frc.robot.sim.SimSmokeTest;
import frc.robot.sim.SimSotmTest;
import frc.robot.sim.SimWsOpModes;
import frc.robot.lib.commands.AlwaysLoop;
import frc.robot.lib.commands.Cmds;
import frc.robot.lib.commands.Periodics;
import frc.robot.opmodes.OpModes;

/**
 * The robot program: an opmode robot (WPILib 2027). The Driver Station lists the opmodes
 * ({@link OpModes}); pick one, then enable.
 *
 * <p>Each loop: the mechanisms' periodic() ({@link Periodics}), the buttons that work while
 * disabled ({@link AlwaysLoop}), the Commands v3 scheduler (only while enabled: v3 does not stop
 * commands at disable by itself, so Robot cancels them all then; while disabled only its gamepad
 * buttons update, see {@link Cmds#runLoop}), the Driver Station features and telemetry.
 */
public class Robot extends OpModeRobot {
    private final RobotContainer m_robotContainer;
    private SimSmokeTest m_smokeTest = null;
    private SimSotmTest m_sotmTest = null;
    private SimCalibrationTest m_calibrationTest = null;
    private SimWsOpModes m_simWsOpModes = null;

    /*
     * AdvantageScope's robot model "2102 2026 Offseason" reads these two root topics (the names the
     * old code used): the robot pose and the poses of its moving parts (turret, hood, intake).
     */
    private final StructPublisher<Pose2d> m_posePublisher =
        NetworkTableInstance.getDefault().getStructTopic("RobotPose", Pose2d.struct).publish();
    private final StructArrayPublisher<Pose3d> m_componentPublisher =
        NetworkTableInstance.getDefault().getStructArrayTopic("Final Poses", Pose3d.struct).publish();
    /** Simulator only: the true robot pose in 3D, with the bump under its wheels. */
    private StructPublisher<Pose3d> m_pose3dPublisher = null;

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    /* log PDH channel currents into the hoot log, next to the Talon signals */
    private final PowerDistribution m_pdh = new PowerDistribution(CanIds.k_pdhPort, CanIds.pdh, ModuleType.REV);

    public Robot() {
        /*
         * Logs. WPILib 2027 sends Telemetry to NetworkTables only; DataLogManager records every
         * NetworkTables value to a .wpilog file (/home/systemcore/logs, or /u/logs with a USB
         * drive), and startDataLog adds the driver station and joystick data. The CTRE devices go
         * to a separate hoot log; open both together in AdvantageScope.
         */
        DataLogManager.start();
        DriverStation.startDataLog(DataLogManager.getLog());
        if (isReal()) {
            SignalLogger.start();
        } else {
            SignalLogger.enableAutoLogging(false); // no hoot files on the laptop in sim
        }

        // Elastic downloads its layout (deploy/elastic-layout.json) from this web server.
        WebServer.start(5800, Filesystem.getDeployDirectory().getPath());

        // Values measured on the robot (calibration file) before anything is built, so each
        // subsystem starts with them.
        Calibration.get();
        m_robotContainer = new RobotContainer();

        /* watch CAN buses, devices, battery and cameras; see health/HealthMonitor.java */
        HealthMonitor.registerDrivetrain(Subsystems.m_drive);
        HealthMonitor.start();

        OpModes.register(this, m_robotContainer);
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        SignalLogger.writeDoubleArray("PDH/ChannelCurrents", m_pdh.getAllCurrents(), "A");
        SignalLogger.writeDouble("PDH/Voltage", m_pdh.getVoltage(), "V");
        HealthMonitor.periodic();
        Periodics.run();
        AlwaysLoop.poll();
        // Runs the scheduler only while enabled; while disabled it still updates the gamepad buttons.
        Cmds.runLoop(Scheduler.getDefault(), RobotState.isEnabled());
        m_robotContainer.periodic();

        Telemetry.log("Match Time", MatchState.getMatchTime());
        m_posePublisher.set(Subsystems.m_drive.getPose());
        m_componentPublisher.set(componentPoses());
        AlertPublisher.publish();
        DriverStationDisplay.updateLines();
    }

    /**
     * Commands v3 keeps commands running while disabled (motors are off, but the commands' state
     * goes on). Commands v2 stopped them at disable, and this robot is built for that: stop them
     * all. Default commands start again at the next enable.
     */
    @Override
    public void disabledInit() {
        Cmds.cancelAll(Scheduler.getDefault());
    }

    /**
     * Poses of the moving parts for the AdvantageScope 3D model (robot asset "2102 2026 Offseason"):
     * turret, hood, intake, in that order, relative to the robot. Sub-projects 2 and 3 fill in the
     * real mechanism positions as they are built (intake done). The numbers are
     * the students' poses from the old Robot.java, which match that AdvantageScope model.
     */
    private Pose3d[] componentPoses() {
        // Built from the CAD of 2026-10-22, where the turret points left (180 degrees from its jig
        // angle), the hood is down and the intake is OUT. Each pose turns or slides its part from there.

        // Turret: turns about its axis at (-152.4, +190.5) mm.
        double turretYaw = m_robotContainer.getTurret().getPosition() * 2 * Math.PI
            + Math.toRadians(ShooterConstants.kTurretZeroOnRobotDeg - ShooterConstants.kTurretCadOnRobotDeg);
        Pose3d turret = new Pose3d(-0.1524, 0.1905, 0, new Rotation3d(0, 0, turretYaw));
        // Hood: rides on the turret and tilts about the flywheel axis (y 274, z 455 mm). Up = its
        // top rises (user: a raised hood hits the trench arm), which is a negative roll here.
        double hoodRad = -Math.toRadians(m_robotContainer.getHood().getAngleDeg());
        Pose3d hood = turret.transformBy(new Transform3d(new Translation3d(0, 0.2742 - 0.1905, 0.4552),
            new Rotation3d(hoodRad, 0, 0)));
        // Intake: slides along its 20 degree slope; the model is drawn fully out, so "in" is the
        // whole stroke back up the slope.
        double back = IntakeConstants.kRackStroke - m_robotContainer.getIntakeRack().getPosition();
        double slope = Math.toRadians(IntakeConstants.kRackSlopeDeg);
        Pose3d intake = new Pose3d(-back * Math.cos(slope), 0, back * Math.sin(slope), Rotation3d.ZERO);
        return new Pose3d[] {turret, hood, intake};
    }

    @Override
    public void simulationInit() {
        m_pose3dPublisher = NetworkTableInstance.getDefault().getStructTopic("RobotPose3d", Pose3d.struct).publish();
        if ("1".equals(System.getenv("SIM_SMOKE"))) {
            m_smokeTest = new SimSmokeTest(m_robotContainer, Subsystems.m_drive);
        }
        if ("1".equals(System.getenv("SIM_SOTM"))) {
            m_sotmTest = new SimSotmTest(m_robotContainer, Subsystems.m_drive);
        }
        if ("1".equals(System.getenv("SIM_CALIB"))) {
            m_calibrationTest = new SimCalibrationTest(m_robotContainer, Subsystems.m_drive);
        }
        if ("1".equals(System.getenv("SIM_WS"))) {
            m_simWsOpModes = new SimWsOpModes();
        }
    }

    @Override
    public void simulationPeriodic() {
        if (m_robotContainer.getFuelSim() != null) {
            m_robotContainer.getFuelSim().periodic();
            m_pose3dPublisher.set(Subsystems.m_drive.getSim().truthPose3d());
        }
        if (m_smokeTest != null) {
            m_smokeTest.periodic();
        }
        if (m_sotmTest != null) {
            m_sotmTest.periodic();
        }
        if (m_calibrationTest != null) {
            m_calibrationTest.periodic();
        }
        if (m_simWsOpModes != null) {
            m_simWsOpModes.periodic();
        }
    }
}
