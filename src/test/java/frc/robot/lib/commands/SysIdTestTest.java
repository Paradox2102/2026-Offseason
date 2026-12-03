package frc.robot.lib.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.sysid.SysIdRoutineLog.State;

import frc.robot.lib.commands.SysIdTest.Direction;

/** The SysId output matches v2's SysIdRoutine: ramp for quasistatic, step for dynamic. */
class SysIdTestTest {
    private final SysIdTest m_test = new SysIdTest(3, 20, v -> {}, s -> {}, null);

    @Test
    void quasistaticRamps() {
        assertEquals(0.0, m_test.outputAt(false, Direction.FORWARD, 0), 1e-9);
        assertEquals(6.0, m_test.outputAt(false, Direction.FORWARD, 2), 1e-9);
        assertEquals(-6.0, m_test.outputAt(false, Direction.REVERSE, 2), 1e-9);
    }

    @Test
    void dynamicSteps() {
        assertEquals(20.0, m_test.outputAt(true, Direction.FORWARD, 0.5), 1e-9);
        assertEquals(-20.0, m_test.outputAt(true, Direction.REVERSE, 5), 1e-9);
    }

    @Test
    void defaultsAreV2s() {
        var test = new SysIdTest(Double.NaN, Double.NaN, v -> {}, s -> {}, null);
        assertEquals(1.0, test.outputAt(false, Direction.FORWARD, 1), 1e-9);
        assertEquals(7.0, test.outputAt(true, Direction.FORWARD, 1), 1e-9);
    }

    @Test
    void statesUseTheSysIdToolNames() {
        assertEquals("quasistatic-forward", SysIdTest.state(false, Direction.FORWARD).toString());
        assertEquals(State.DYNAMIC_REVERSE, SysIdTest.state(true, Direction.REVERSE));
    }
}
