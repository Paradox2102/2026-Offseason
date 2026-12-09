package frc.robot.lib.commands;

import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

/**
 * Enables or disables the simulated robot for a test. Since WPILib 2027 alpha 8, the Commands v3
 * scheduler refuses a command on a mechanism while the robot is disabled, so tests that run such
 * commands enable the robot first (and disable it after, for the next test).
 */
public final class SimEnable {
    private SimEnable() {}

    public static void set(boolean enabled) {
        HAL.initialize();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
        DriverStationBackend.refreshData();
    }
}
