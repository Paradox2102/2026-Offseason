package frc.robot.opmodes;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.PeriodicOpMode;

import frc.robot.lib.commands.OpModeBindings;

/**
 * What every opmode of this robot does. The Driver Station makes the opmode when it is picked
 * (robot disabled), calls start() at enable, periodic() while enabled, end() at disable, then
 * close(). A new one is made for the next enable.
 *
 * <ul>
 *   <li>Its controller bindings live in {@link #m_bindings}: polled every loop, closed with the
 *       opmode, so they never act in another opmode.
 *   <li>{@link #enabledCommand()}: scheduled at enable. It is canceled at disable (Robot cancels
 *       every command) or when another opmode is picked (Commands v3 scopes a command scheduled
 *       by an opmode to that opmode).
 * </ul>
 */
public abstract class BaseOpMode extends PeriodicOpMode {
    protected final OpModeBindings m_bindings = new OpModeBindings();
    private String m_problem = "";

    /** The command to run while enabled, or null. Made fresh at each enable. */
    protected Command enabledCommand() {
        return null;
    }

    /** Called at enable, before {@link #enabledCommand()} is scheduled. */
    protected void onStart() {}

    /** Called when the opmode is closed. */
    protected void onClose() {}

    /** Why the enabled command did not start, or "". */
    public String problem() {
        return m_problem;
    }

    @Override
    public final void start() {
        onStart();
        Command command = enabledCommand();
        if (command != null) {
            var result = Scheduler.getDefault().schedule(command);
            m_problem = result.successful() ? "" : command.name() + " did not start: " + result;
            if (!m_problem.isEmpty()) {
                System.out.println("OpMode: " + m_problem);
            }
        }
    }

    @Override
    public void disabledPeriodic() {
        m_bindings.poll();
    }

    @Override
    public void periodic() {
        m_bindings.poll();
    }

    @Override
    public final void close() {
        m_bindings.close();
        onClose();
    }
}
