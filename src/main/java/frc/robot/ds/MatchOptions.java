package frc.robot.ds;

import java.util.ArrayList;
import java.util.List;
import org.wpilib.driverstation.DSGamepadChooser;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.telemetry.Telemetry;

/**
 * Match options, picked with the driver's gamepad before the match and shown on the Driver
 * Station display (2027 DS: {@link DSGamepadChooser}).
 *
 * <p>While the robot is disabled: D-pad up/down picks a line, left/right changes its value. While
 * enabled the D-pad drives the robot, so the options do not change then.
 *
 * <ul>
 *   <li>Auto delay s: wait this long before the auto's first move (0 to 5, default 0).
 *   <li>Auto shoot time s: no ball sensor, so a stop-and-shoot in auto feeds this long (1 to 5,
 *       default 2.5).
 *   <li>Shoot on the move: On aims with the robot's speed and shoots while moving; Off aims as if
 *       still and shoots only when (nearly) still.
 * </ul>
 */
public class MatchOptions {
    public static final String kAutoDelay = "Auto delay s";
    public static final String kShootTime = "Auto shoot time s";
    public static final String kShootOnTheMove = "Shoot on the move";

    private final DSGamepadChooser m_chooser;

    public MatchOptions(Gamepad gamepad) {
        m_chooser = new DSGamepadChooser(gamepad);
        m_chooser.addOptions(kAutoDelay, steps(0, 5, 0.5, 0));
        m_chooser.addOptions(kShootTime, steps(1, 5, 0.5, 2.5));
        m_chooser.addOptions(kShootOnTheMove, "On", "Off");
    }

    /**
     * The values from {@code min} to {@code max} by {@code step}, as text, turned so that
     * {@code first} comes first: the chooser starts on its first option, and left/right wraps.
     */
    static List<String> steps(double min, double max, double step, double first) {
        List<String> values = new ArrayList<>();
        int count = (int) Math.round((max - min) / step);
        int start = (int) Math.round((first - min) / step);
        for (int i = 0; i <= count; i++) {
            int k = (start + i) % (count + 1);
            values.add(format(min + k * step));
        }
        return values;
    }

    private static String format(double value) {
        return value == Math.rint(value) ? String.valueOf((long) value) : String.valueOf(value);
    }

    /** Call every loop. Reads the D-pad and shows the lines only while {@code disabled}. */
    public void update(boolean disabled) {
        if (disabled) {
            m_chooser.update();
        }
        Telemetry.log("Match Options/Auto Delay s", autoDelay());
        Telemetry.log("Match Options/Auto Shoot Time s", shootTime());
        Telemetry.log("Match Options/Shoot On The Move", shootOnTheMove());
    }

    public double autoDelay() {
        return Double.parseDouble(m_chooser.getSelected(kAutoDelay));
    }

    public double shootTime() {
        return Double.parseDouble(m_chooser.getSelected(kShootTime));
    }

    public boolean shootOnTheMove() {
        return "On".equals(m_chooser.getSelected(kShootOnTheMove));
    }
}
