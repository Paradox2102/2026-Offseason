package frc.robot.opmodes;

import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.hal.RobotMode;

import frc.robot.RobotContainer;
import frc.robot.commands.DriveCommands;
import frc.robot.health.SwerveHealth;
import frc.robot.lib.commands.Cmds;

/**
 * The Driver Station opmode list. Pick one on the DS, then enable.
 *
 * <ul>
 *   <li>Teleop (group "Drive"): Match, Practice (half speed).
 *   <li>Autonomous (group "Auto"): one per routine, "Do nothing" first.
 *   <li>Utility (group "Calibration"): one per calibration procedure.
 *   <li>Utility (group "Pit"): swerve self-test, wheels forward, zero the turret in its jig,
 *       reset the heading.
 *   <li>Utility (group "Tuning"): wheel radius.
 * </ul>
 */
public final class OpModes {
    public static final double kPracticeSpeed = 0.5;

    private OpModes() {}

    public static void register(OpModeRobot robot, RobotContainer c) {
        robot.addOpMode(RobotMode.TELEOPERATED, "Match", "Drive", "Full speed", () -> new TeleopOpMode(c, 1.0));
        robot.addOpMode(RobotMode.TELEOPERATED, "Practice", "Drive", "Half speed (drive and turn)",
            () -> new TeleopOpMode(c, kPracticeSpeed));

        for (String name : c.getAutos().names()) {
            robot.addOpMode(RobotMode.AUTONOMOUS, name, "Auto", () -> new AutoOpMode(c, name));
        }

        for (var procedure : c.getCalibration().procedures()) {
            robot.addOpMode(RobotMode.UTILITY, procedure.name(), "Calibration", procedure.instructions(),
                () -> new CalibrationOpMode(c, procedure));
        }

        var drive = c.getDrive();
        robot.addOpMode(RobotMode.UTILITY, "Swerve self-test", "Pit",
            "Spins one slow turn in place and checks each module's clocking. 1 m of room around the robot.",
            () -> new ActionOpMode(() -> SwerveHealth.clockingSelfTest(drive)));
        robot.addOpMode(RobotMode.UTILITY, "Wheels forward", "Pit", "Points every wheel straight ahead",
            () -> new ActionOpMode(() -> SwerveHealth.wheelsForward(drive)));
        robot.addOpMode(RobotMode.UTILITY, "Zero turret (in jig)", "Pit", "The turret is in its jig: enable to zero it",
            () -> new ActionOpMode(() -> Cmds.once("Zero turret (in jig)", c.getTurret()::zeroInJig)));
        robot.addOpMode(RobotMode.UTILITY, "Reset heading", "Pit", "Enable: the robot's heading now is \"away from the driver\"",
            () -> new ActionOpMode(() -> DriveCommands.resetHeading(drive)));
        robot.addOpMode(RobotMode.UTILITY, "Wheel radius", "Tuning",
            "Spins slowly in place; disable after at least one turn to print the wheel radius",
            () -> new ActionOpMode(drive::wheelRadiusCharacterization));

        robot.publishOpModes();
    }
}
