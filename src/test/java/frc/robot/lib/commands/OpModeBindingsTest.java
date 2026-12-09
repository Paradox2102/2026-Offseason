package frc.robot.lib.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;

/**
 * Opmode command bindings act only while enabled, and a closed opmode's bindings never act again.
 * Since WPILib 2027 alpha 8, OpModeRobot closes the opmode at disable and makes it again with the
 * same opmode id; Commands v3 triggers live per opmode id, so the old ones would still fire.
 */
class OpModeBindingsTest {
    private final Scheduler m_scheduler = Scheduler.createIndependentScheduler();
    private boolean m_enabled = true;
    private boolean m_button = false;

    private OpModeBindings bindings() {
        return new OpModeBindings(m_scheduler, () -> m_enabled);
    }

    /** One robot loop: the opmode polls its bindings, then the scheduler runs. */
    private void loop(OpModeBindings b) {
        b.poll();
        m_scheduler.run();
    }

    @Test
    void whileTrueRunsWhileHeldAndStopsOnRelease() {
        var b = bindings();
        var command = Cmds.loop("Held", () -> {});
        b.whileTrue(() -> m_button, command);
        loop(b);
        assertFalse(m_scheduler.isScheduledOrRunning(command));
        m_button = true;
        loop(b);
        assertTrue(m_scheduler.isRunning(command));
        m_button = false;
        loop(b);
        assertFalse(m_scheduler.isScheduledOrRunning(command));
    }

    @Test
    void commandsWaitForEnable() {
        m_enabled = false;
        var b = bindings();
        int[] runs = {0};
        b.onTrue(() -> m_button, Cmds.once("Press", () -> runs[0]++));
        m_button = true;
        loop(b);
        loop(b);
        assertEquals(0, runs[0]);
        // Held through the enable: it starts then, as a trigger did.
        m_enabled = true;
        loop(b);
        loop(b);
        assertEquals(1, runs[0]);
    }

    @Test
    void closeCancelsItsCommands() {
        var b = bindings();
        var command = Cmds.loop("Held", () -> {});
        b.whileTrue(() -> m_button, command);
        m_button = true;
        loop(b);
        assertTrue(m_scheduler.isRunning(command));
        b.close();
        m_scheduler.run();
        assertFalse(m_scheduler.isScheduledOrRunning(command));
    }

    @Test
    void aClosedOpModeNeverFiresAgain() {
        int[] runs = {0};
        var first = bindings();
        first.onTrue(() -> m_button, Cmds.once("Press", () -> runs[0]++));
        first.close();
        // The same opmode made again (as after a disable): one press runs the command once.
        var second = bindings();
        second.onTrue(() -> m_button, Cmds.once("Press", () -> runs[0]++));
        loop(second);
        m_button = true;
        first.poll();
        loop(second);
        loop(second);
        assertEquals(1, runs[0]);
    }
}
