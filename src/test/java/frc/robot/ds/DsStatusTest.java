package frc.robot.ds;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class DsStatusTest {
    private static String text(String[][] lines, String key) {
        for (var line : lines) {
            if (line[0].equals(key)) {
                return line[1];
            }
        }
        return null;
    }

    @Test
    void statusLines() {
        var lines = DsStatus.lines("Match", new DsStatus.Status(false, "no field position (vision)", false, "out", 2,
            "Near a trench"), null);
        assertEquals("Opmode: Match", text(lines, "mode"));
        assertTrue(text(lines, "pose").contains("NONE"));
        assertEquals("Shot: blocked by no field position (vision)", text(lines, "shot"));
        assertEquals("Alerts: 2, Near a trench", text(lines, "alerts"));
        assertEquals(null, text(lines, "cal-name"));
    }

    @Test
    void calibrationLinesOnlyWhenPicked() {
        var lines = DsStatus.lines("Hood zero", new DsStatus.Status(true, "", true, "out", 0, ""),
            new DsStatus.CalibrationLines("Hood zero", "homed", "A: home", new String[] {"pos 0", "", "", ""}, ""));
        assertEquals("Shot: READY", text(lines, "shot"));
        assertEquals("Calibration: Hood zero", text(lines, "cal-name"));
        assertEquals("  pos 0", text(lines, "cal-r0"));
        assertEquals(null, text(lines, "cal-r1"));
    }
}
