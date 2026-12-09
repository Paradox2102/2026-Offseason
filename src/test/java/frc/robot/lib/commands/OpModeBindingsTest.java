package frc.robot.lib.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.simulation.DriverStationSim;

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

    /** One disabled robot loop, as Robot does it. */
    private void disabledLoop(OpModeBindings b) {
        b.poll();
        Cmds.runLoop(m_scheduler, false);
    }

    private static void pressButton(int port, int button, boolean pressed) {
        DriverStationSim.setJoystickButtonsMaximumIndex(port, 16);
        DriverStationSim.setJoystickButton(port, button, pressed);
        DriverStationSim.notifyNewData();
        DriverStationBackend.refreshData();
    }

    /**
     * A gamepad button is a Commands v3 Trigger, whose value changes only when the scheduler's
     * button loop polls it. While disabled the scheduler does not run, so the loop must still be
     * polled: else a disabled-time button (reset heading, calibration capture) never fires.
     */
    @Test
    void aGamepadButtonWorksWhileDisabled() {
        SimEnable.set(false);
        m_enabled = false;
        var pad = new CommandGamepad(m_scheduler, 4);
        var b = bindings();
        int[] presses = {0};
        b.onPressAlways(pad.faceDown(), () -> presses[0]++);
        var command = Cmds.loop("Held", () -> {});
        b.whileTrue(pad.faceDown(), command);
        try {
            disabledLoop(b);
            pressButton(4, 0, true);
            disabledLoop(b);
            disabledLoop(b);
            assertEquals(1, presses[0], "the press reaches the disabled-time action");
            assertFalse(m_scheduler.isScheduledOrRunning(command), "commands still wait for enable");
        } finally {
            pressButton(4, 0, false);
        }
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
