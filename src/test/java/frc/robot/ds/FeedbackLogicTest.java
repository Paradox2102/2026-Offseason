package frc.robot.ds;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

import frc.robot.ds.FeedbackLogic.Inputs;
import frc.robot.ds.FeedbackLogic.Light;

class FeedbackLogicTest {
    private final FeedbackLogic m_logic = new FeedbackLogic();

    private static Inputs in(boolean pose, boolean held, boolean ready, boolean trench) {
        return new Inputs(true, pose, held, ready, trench);
    }

    @Test
    void firstPoseGivesAShortLightRumble() {
        assertEquals(0, m_logic.update(0.0, in(false, false, false, false)).rumble());
        assertEquals(FeedbackLogic.kLight, m_logic.update(0.02, in(true, false, false, false)).rumble());
        assertEquals(FeedbackLogic.kLight, m_logic.update(0.2, in(true, false, false, false)).rumble());
        assertEquals(0, m_logic.update(0.25, in(true, false, false, false)).rumble());
    }

    @Test
    void aPoseAtBootIsNotARumble() {
        assertEquals(0, m_logic.update(0.0, in(true, false, false, false)).rumble());
    }

    @Test
    void readyWhileHoldingTheTriggerRumbles() {
        m_logic.update(0.0, in(true, true, false, false));
        assertEquals(FeedbackLogic.kLight, m_logic.update(0.02, in(true, true, true, false)).rumble());
        // Ready without the trigger held: no rumble.
        var other = new FeedbackLogic();
        other.update(0.0, in(true, false, false, false));
        assertEquals(0, other.update(0.02, in(true, false, true, false)).rumble());
    }

    @Test
    void trenchAlertIsStrongForHalfASecond() {
        m_logic.update(0.0, in(true, false, false, false));
        assertEquals(FeedbackLogic.kStrong, m_logic.update(1.0, in(true, false, false, true)).rumble());
        assertEquals(FeedbackLogic.kStrong, m_logic.update(1.45, in(true, false, false, true)).rumble());
        assertEquals(0, m_logic.update(1.55, in(true, false, false, true)).rumble());
    }

    @Test
    void lightShowsPoseAndReady() {
        assertEquals(Light.RED, m_logic.update(0, in(false, false, false, false)).light());
        assertEquals(Light.YELLOW, m_logic.update(1, in(true, false, false, false)).light());
        assertEquals(Light.GREEN, m_logic.update(2, in(true, false, true, false)).light());
    }

    @Test
    void nothingWhileDisabled() {
        m_logic.update(0.0, new Inputs(false, false, false, false, false));
        var out = m_logic.update(0.02, new Inputs(false, true, false, false, true));
        assertEquals(0, out.rumble());
        assertEquals(Light.OFF, out.light());
    }
}
