package frc.robot.lib.commands;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.event.BooleanEvent;
import org.wpilib.event.EventLoop;

/**
 * The controller bindings of one opmode. The opmode makes them when it is picked on the Driver
 * Station, polls them every loop, and closes them when it is closed: a binding of one opmode never
 * fires in another.
 *
 * <p>Two kinds:
 * <ul>
 *   <li>Button actions ({@link #onPress}, {@link #onPressAlways}): a plain method call when the
 *       button goes down. Most only while enabled (v2: a runOnce command, which the scheduler
 *       dropped while disabled); "always" ones also while disabled (v2: ignoringDisable).
 *   <li>Commands ({@link #whileTrue}, {@link #onTrue}): started and canceled on the scheduler,
 *       only while enabled. A button held through the enable starts its command then.
 * </ul>
 *
 * <p>Not Commands v3 Triggers: since WPILib 2027 alpha 8 a Trigger lives as long as its opmode id
 * is picked, and Trigger.unbind() is gone. OpModeRobot closes the opmode at each disable and makes
 * it again with the same id, so the old triggers would still fire (each button twice).
 */
public final class OpModeBindings implements AutoCloseable {
    private final Scheduler m_scheduler;
    private final BooleanSupplier m_enabled;
    private final EventLoop m_loop = new EventLoop();
    private final List<Command> m_commands = new ArrayList<>();

    public OpModeBindings() {
        this(Scheduler.getDefault(), RobotState::isEnabled);
    }

    /** For tests: {@code enabled} stands in for the robot's enabled state. */
    OpModeBindings(Scheduler scheduler, BooleanSupplier enabled) {
        m_scheduler = scheduler;
        m_enabled = enabled;
    }

    /** Call {@code action} when {@code button} goes down, while enabled. */
    public void onPress(BooleanSupplier button, Runnable action) {
        new BooleanEvent(m_loop, button).rising().ifHigh(() -> {
            if (m_enabled.getAsBoolean()) {
                action.run();
            }
        });
    }

    /** Call {@code action} when {@code button} goes down, enabled or disabled. */
    public void onPressAlways(BooleanSupplier button, Runnable action) {
        new BooleanEvent(m_loop, button).rising().ifHigh(action);
    }

    /** Run {@code command} while {@code condition} is true (and the robot is enabled). */
    public void whileTrue(BooleanSupplier condition, Command command) {
        var active = whileEnabled(condition);
        active.rising().ifHigh(() -> m_scheduler.schedule(command));
        active.falling().ifHigh(() -> m_scheduler.cancel(command));
        m_commands.add(command);
    }

    /** Start {@code command} when {@code condition} becomes true (while enabled). */
    public void onTrue(BooleanSupplier condition, Command command) {
        whileEnabled(condition).rising().ifHigh(() -> m_scheduler.schedule(command));
        m_commands.add(command);
    }

    private BooleanEvent whileEnabled(BooleanSupplier condition) {
        return new BooleanEvent(m_loop, () -> m_enabled.getAsBoolean() && condition.getAsBoolean());
    }

    /** Call every loop, enabled or disabled. */
    public void poll() {
        m_loop.poll();
    }

    /** Stops every binding and cancels the commands they started. */
    @Override
    public void close() {
        m_loop.clear();
        for (var command : m_commands) {
            m_scheduler.cancel(command);
        }
        m_commands.clear();
    }
}
