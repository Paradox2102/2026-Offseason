package frc.robot.lib.commands;

import java.util.function.BooleanSupplier;
import org.wpilib.event.BooleanEvent;
import org.wpilib.event.EventLoop;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

/**
 * Buttons that must work while the robot is disabled.
 *
 * <p>The Commands v3 scheduler runs only while the robot is enabled (see Robot), and v3 has no
 * "ignoringDisable". A button that only changes a value (reset the heading, save the calibration
 * file, zero the turret in its jig) goes here instead: Robot polls this loop every loop, enabled
 * or not.
 */
public final class AlwaysLoop {
    private static final EventLoop s_loop = new EventLoop();

    private AlwaysLoop() {}

    /** Run {@code action} once each time {@code button} is pressed. */
    public static void onPress(BooleanSupplier button, Runnable action) {
        new BooleanEvent(s_loop, button).rising().ifHigh(action);
    }

    /**
     * A dashboard button: an Elastic toggle that runs {@code action} when it is set true, then
     * clears itself.
     */
    public static TunableBoolean dashboardButton(String name, Runnable action) {
        TunableBoolean button = Tunables.addBoolean(name, false);
        s_loop.bind(() -> {
            if (button.get()) {
                button.set(false);
                action.run();
            }
        });
        return button;
    }

    /** Call every loop. */
    public static void poll() {
        s_loop.poll();
    }

    /** Tests only: forget every button. */
    public static void clear() {
        s_loop.clear();
    }
}
