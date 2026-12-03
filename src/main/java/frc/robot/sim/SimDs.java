package frc.robot.sim;

import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

/** Sim tests: pick a Driver Station opmode by name, as a driver would on the DS. */
public final class SimDs {
    private SimDs() {}

    /**
     * Pick the opmode {@code name} of {@code mode} and set the robot mode. Not found: an error,
     * since the test would then run nothing.
     */
    public static void select(RobotMode mode, String name) {
        for (var option : DriverStationSim.getOpModeOptions()) {
            if (option.getMode() == mode && option.name.equals(name)) {
                DriverStationSim.setRobotMode(mode);
                DriverStationSim.setOpMode(option.id);
                DriverStationSim.notifyNewData();
                return;
            }
        }
        throw new IllegalStateException("No " + mode + " opmode \"" + name + "\" on the DS list");
    }
}
