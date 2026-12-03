package frc.robot.calibration;


import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import frc.robot.lib.commands.SysIdTest.Direction;
import frc.robot.lib.commands.OpModeBindings;

import frc.robot.subsystems.drive.Drive;

/**
 * Drive SysId on blocks or on carpet: bumpers pick the routine (translation, steer, rotation),
 * A/B quasistatic forward/reverse, X/Y dynamic forward/reverse (held). Run it from the Utility
 * opmode "Drive SysId" (group Calibration).
 */
public class SysIdProcedure extends Procedure {
    private final Drive m_drive;
    private Drive.Routine m_routine = Drive.Routine.TRANSLATION;

    SysIdProcedure(Drive drive) {
        super("Drive SysId");
        m_drive = drive;
        m_instructions = "Bumpers: routine. Hold A/B: quasistatic forward/reverse; X/Y: dynamic forward/reverse."
            + " Release to stop. Logs go to the hoot log";
    }

    @Override
    void bind(CommandGamepad pad, OpModeBindings b) {
        var routines = Drive.Routine.values();
        b.onPressAlways(pad.leftBumper(),
            () -> m_routine = routines[(m_routine.ordinal() + routines.length - 1) % routines.length]);
        b.onPressAlways(pad.rightBumper(),
            () -> m_routine = routines[(m_routine.ordinal() + 1) % routines.length]);
        b.whileTrue(pad.faceDown(), selected(Direction.FORWARD, false));
        b.whileTrue(pad.faceRight(), selected(Direction.REVERSE, false));
        b.whileTrue(pad.faceLeft(), selected(Direction.FORWARD, true));
        b.whileTrue(pad.faceUp(), selected(Direction.REVERSE, true));
    }

    /**
     * Built when pressed, so it uses the routine picked at that moment. It holds the drive itself,
     * so the press interrupts the drive at once (v2: defer with the drive as requirement).
     */
    private Command selected(Direction direction, boolean dynamic) {
        return Command.requiring(m_drive).executing(coroutine -> coroutine.await(m_drive.sysId(m_routine, direction, dynamic)))
            .named("SysId " + (dynamic ? "dynamic " : "quasistatic ") + direction);
    }

    public Drive.Routine routine() {
        return m_routine;
    }

    @Override
    boolean saveWithY() {
        return false;
    }

    @Override
    void periodic() {
        m_step = "Routine: " + m_routine.name();
        m_readings[0] = "";
        m_readings[1] = "";
        m_readings[2] = "";
        m_readings[3] = "";
    }
}
