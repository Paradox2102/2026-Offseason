package frc.robot.ds;

import java.util.function.Supplier;
import org.wpilib.driverstation.DriverStationDisplay;
import org.wpilib.driverstation.RobotState;

/**
 * Status lines on the 2027 Driver Station display. The display keeps lines for one loop only, so
 * they are added every loop, and Robot sends them with {@code DriverStationDisplay.updateLines()}.
 */
public class DsStatus {
    /** The robot state the lines show. */
    public record Status(boolean hasFieldPose, String shotBlockedBy, boolean shotReady, String intake,
                         int alerts, String worstAlert) {}

    /** The calibration procedure's lines, when a Calibration opmode is picked. */
    public record CalibrationLines(String name, String step, String instructions, String[] readings, String message) {}

    private final Supplier<Status> m_status;
    private final Supplier<CalibrationLines> m_calibration;

    public DsStatus(Supplier<Status> status, Supplier<CalibrationLines> calibration) {
        m_status = status;
        m_calibration = calibration;
    }

    /** The lines for this loop (also used by the tests). */
    public static String[][] lines(String opMode, Status s, CalibrationLines c) {
        var lines = new java.util.ArrayList<String[]>();
        lines.add(new String[] {"mode", "Opmode: " + (opMode.isEmpty() ? "(none picked)" : opMode)});
        lines.add(new String[] {"pose", "Field pose: " + (s.hasFieldPose() ? "OK" : "NONE (no vision, no auto start)")});
        lines.add(new String[] {"shot", "Shot: " + (s.shotReady() ? "READY"
            : s.shotBlockedBy().isEmpty() ? "-" : "blocked by " + s.shotBlockedBy())});
        lines.add(new String[] {"intake", "Intake: " + s.intake()});
        lines.add(new String[] {"alerts", "Alerts: " + (s.alerts() == 0 ? "none" : s.alerts() + ", " + s.worstAlert())});
        if (c != null) {
            lines.add(new String[] {"cal-name", "Calibration: " + c.name()});
            lines.add(new String[] {"cal-step", "Step: " + c.step()});
            lines.add(new String[] {"cal-instr", c.instructions()});
            for (int i = 0; i < c.readings().length; i++) {
                if (!c.readings()[i].isEmpty()) {
                    lines.add(new String[] {"cal-r" + i, "  " + c.readings()[i]});
                }
            }
            if (!c.message().isEmpty()) {
                lines.add(new String[] {"cal-msg", c.message()});
            }
        }
        return lines.toArray(new String[0][]);
    }

    /** Call every loop, before {@code DriverStationDisplay.updateLines()}. */
    public void update() {
        for (var line : lines(RobotState.getOpMode(), m_status.get(), m_calibration.get())) {
            DriverStationDisplay.addKeyedLine(line[0], line[1]);
        }
    }
}
