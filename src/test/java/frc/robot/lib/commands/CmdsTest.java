package frc.robot.lib.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

/** The v2-style helpers behave as their v2 namesakes did. Each test has its own scheduler. */
class CmdsTest {
    /** Alpha 8: the scheduler runs mechanism commands only while enabled. */
    @BeforeEach
    void enable() {
        SimEnable.set(true);
    }

    @AfterEach
    void disable() {
        SimEnable.set(false);
    }

    private final Scheduler m_scheduler = Scheduler.createIndependentScheduler();

    /** A mechanism on this test's scheduler. */
    private final class Mech implements Mechanism {
        @Override
        public Scheduler getRegisteredScheduler() {
            return m_scheduler;
        }
    }

    private void loops(int n) {
        for (int i = 0; i < n; i++) {
            m_scheduler.run();
        }
    }

    @Test
    void onceRunsOneTimeAndEnds() {
        int[] runs = {0};
        var command = Cmds.once("Once", () -> runs[0]++);
        m_scheduler.schedule(command);
        loops(5);
        assertEquals(1, runs[0]);
        assertFalse(m_scheduler.isScheduledOrRunning(command));
    }

    @Test
    void loopRunsEveryLoopUntilCanceled() {
        int[] runs = {0};
        var command = Cmds.loop("Loop", () -> runs[0]++);
        m_scheduler.schedule(command);
        loops(4);
        assertEquals(4, runs[0]);
        m_scheduler.cancel(command);
        loops(3);
        assertEquals(4, runs[0]);
    }

    @Test
    void runEndCallsEndWhenCanceled() {
        List<String> log = new ArrayList<>();
        var command = Cmds.runEnd("RunEnd", () -> log.add("run"), () -> log.add("end"), new Mech());
        m_scheduler.schedule(command);
        loops(2);
        m_scheduler.cancel(command);
        assertEquals(List.of("run", "run", "end"), log);
    }

    @Test
    void wrapRunsBeforeAndAfterOnNormalEnd() {
        List<String> log = new ArrayList<>();
        var inner = Cmds.once("Inner", () -> log.add("inner"));
        var command = Cmds.wrap("Wrap", inner, () -> log.add("before"), () -> log.add("after"));
        m_scheduler.schedule(command);
        loops(5);
        assertEquals(List.of("before", "inner", "after"), log);
    }

    @Test
    void wrapRunsAfterOnceWhenCanceled() {
        List<String> log = new ArrayList<>();
        var mech = new Mech();
        var inner = Cmds.loop("Inner", () -> {}, mech);
        var command = Cmds.wrap("Wrap", inner, () -> log.add("before"), () -> log.add("after"));
        m_scheduler.schedule(command);
        loops(3);
        m_scheduler.cancel(command);
        loops(2);
        assertEquals(List.of("before", "after"), log);
        assertTrue(command.requires(mech), "the wrapper holds what the inner command holds");
    }

    @Test
    void aNewCommandOnTheSameMechanismInterruptsTheOld() {
        var mech = new Mech();
        List<String> log = new ArrayList<>();
        var first = Cmds.runEnd("First", () -> {}, () -> log.add("first ended"), mech);
        var second = Cmds.loop("Second", () -> {}, mech);
        m_scheduler.schedule(first);
        loops(2);
        m_scheduler.schedule(second);
        loops(2);
        assertEquals(List.of("first ended"), log);
        assertTrue(m_scheduler.isRunning(second));
    }

    @Test
    void isFreeWhileOnlyTheDefaultCommandRuns() {
        var mech = new Mech();
        mech.setDefaultCommand(Cmds.loop("Default", () -> {}, mech));
        loops(2);
        assertTrue(Cmds.isFree(mech));
        var command = Cmds.loop("Busy", () -> {}, mech);
        m_scheduler.schedule(command);
        loops(1);
        assertFalse(Cmds.isFree(mech));
        m_scheduler.cancel(command);
        loops(1);
        assertTrue(Cmds.isFree(mech));
    }

    @Test
    void eitherPicksWhenItStarts() {
        boolean[] pick = {false};
        List<String> log = new ArrayList<>();
        Command command = Cmds.either("Either", Cmds.once("A", () -> log.add("a")), Cmds.once("B", () -> log.add("b")),
            () -> pick[0]);
        pick[0] = true;
        m_scheduler.schedule(command);
        loops(3);
        assertEquals(List.of("a"), log);
    }

    @Test
    void cancelAllTakesACancelHookThatCancelsAnother() {
        var other = Cmds.loop("Other", () -> {}, new Mech());
        var first = Cmds.runEnd("First", () -> {}, () -> m_scheduler.cancel(other), new Mech());
        m_scheduler.schedule(other);
        m_scheduler.schedule(first);
        loops(2);
        Cmds.cancelAll(m_scheduler);
        assertTrue(m_scheduler.getRunningCommands().isEmpty());
        assertTrue(m_scheduler.getQueuedCommands().isEmpty());
    }
}
