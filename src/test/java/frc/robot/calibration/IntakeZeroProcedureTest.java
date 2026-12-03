package frc.robot.calibration;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** Intake zero by hand: a stroke far off the CAD stroke (0.324 m) is refused. */
class IntakeZeroProcedureTest {
    @Test
    void theRobotsStrokesPass() {
        assertEquals("", IntakeZeroProcedure.check("left", 0.3335));
        assertEquals("", IntakeZeroProcedure.check("right", 0.3422));
    }

    @Test
    void aSideNotFullyInOrNotAtRestIsRefused() {
        assertTrue(IntakeZeroProcedure.check("left", 0.25).startsWith("left moved 0.2500 m"));
        assertTrue(IntakeZeroProcedure.check("right", 0.36).contains("+11 %"));
    }
}
