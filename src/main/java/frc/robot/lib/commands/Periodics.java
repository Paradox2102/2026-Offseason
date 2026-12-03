package frc.robot.lib.commands;

import java.util.ArrayList;
import java.util.List;
import org.wpilib.framework.RobotBase;

/**
 * The periodic() of every mechanism and helper, in the order they were made.
 *
 * <p>Commands v2 called each subsystem's periodic() before it ran the commands. A Commands v3
 * {@link org.wpilib.command3.Mechanism} has no periodic(), so each one registers it here, and
 * Robot calls {@link #run()} every loop (also while disabled) before the scheduler. In the
 * simulator each one's simulationPeriodic() follows its periodic(), as in v2.
 */
public final class Periodics {
    private static final List<Runnable> s_callbacks = new ArrayList<>();
    private static final boolean s_simulation = RobotBase.isSimulation();

    private Periodics() {}

    /** Add a periodic callback. Call once, from a constructor. */
    public static synchronized void register(Runnable callback) {
        s_callbacks.add(callback);
    }

    /** Add a periodic callback and its simulator-only callback (run right after it, in sim). */
    public static synchronized void register(Runnable callback, Runnable simulationCallback) {
        s_callbacks.add(() -> {
            callback.run();
            if (s_simulation) {
                simulationCallback.run();
            }
        });
    }

    /** Run every callback once, in the order they were added. Call every loop. */
    public static synchronized void run() {
        for (var callback : s_callbacks) {
            callback.run();
        }
    }

    /** Tests only: forget every callback. */
    public static synchronized void clear() {
        s_callbacks.clear();
    }
}
