package frc.robot.lib.commands;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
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
 *   <li>Commands ({@link #whileTrue}, {@link #onTrue}): Commands v3 trigger bindings. They act
 *       only while enabled, because the scheduler runs only then.
 * </ul>
 */
public final class OpModeBindings implements AutoCloseable {
    private final EventLoop m_loop = new EventLoop();
    private final List<Trigger> m_triggers = new ArrayList<>();

    /** Call {@code action} when {@code button} goes down, while enabled. */
    public void onPress(BooleanSupplier button, Runnable action) {
        new BooleanEvent(m_loop, button).rising().ifHigh(() -> {
            if (RobotState.isEnabled()) {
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
        var trigger = new Trigger(condition);
        trigger.whileTrue(command);
        m_triggers.add(trigger);
    }

    /** Start {@code command} when {@code condition} becomes true (while enabled). */
    public void onTrue(BooleanSupplier condition, Command command) {
        var trigger = new Trigger(condition);
        trigger.onTrue(command);
        m_triggers.add(trigger);
    }

    /** Call every loop, enabled or disabled. */
    public void poll() {
        m_loop.poll();
    }

    @Override
    public void close() {
        for (var trigger : m_triggers) {
            trigger.unbind();
        }
        m_triggers.clear();
        m_loop.clear();
    }
}
