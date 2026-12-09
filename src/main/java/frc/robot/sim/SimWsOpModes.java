package frc.robot.sim;

import java.util.HashSet;
import java.util.Set;

import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.SimDevice;
import org.wpilib.hardware.hal.SimEnum;
import org.wpilib.simulation.DriverStationSim;

/**
 * Opmode picker for the headless WebSocket sim (SIM_WS=1, tools/sim-ws.sh). WPILib 2027 alpha 8
 * cannot select an opmode over the WebSocket (allwpilib#9660 came later), so the wpilib-simulator
 * CLI selects one through the SimDevice "SimDS":
 *
 * <pre>
 *   wpilib-simulator send SimDevice SimDS '{"&gt;opmode": "Match"}'
 *   wpilib-simulator enable
 * </pre>
 *
 * <p>The value is the opmode's name on the DS list ("none" = no opmode; a name used in two robot
 * modes gets the mode in front, ex. "AUTONOMOUS: Test"). It also sets the opmode's robot mode, so
 * enable with no --mode. As on the DS, a change made while enabled waits for the next disable.
 * The names are printed at startup (build/sim-ws.log). Delete this class when the robot code moves
 * to a WPILib with #9660: then use {@code wpilib-simulator enable --opmode "Match"}.
 */
public final class SimWsOpModes {
    private OpModeOption[] m_options;
    private String[] m_names;
    private SimEnum m_opMode;
    private int m_applied = 0;
    private boolean m_waitPrinted = false;

    /** Call from simulationPeriodic. */
    public void periodic() {
        if (m_opMode == null && !create()) {
            return;
        }
        int selected = m_opMode.get();
        if (selected == m_applied) {
            return;
        }
        if (RobotState.isEnabled()) {
            if (!m_waitPrinted) {
                System.out.println("SimDS: opmode \"" + m_names[selected] + "\" waits for disable");
                m_waitPrinted = true;
            }
            return;
        }
        m_waitPrinted = false;
        m_applied = selected;
        if (selected == 0) {
            DriverStationSim.setOpMode(0);
        } else {
            OpModeOption option = m_options[selected - 1];
            DriverStationSim.setRobotMode(option.getMode());
            DriverStationSim.setOpMode(option.id);
        }
        DriverStationSim.notifyNewData();
        System.out.println("SimDS: opmode \"" + m_names[selected] + "\"");
    }

    /** Makes the SimDevice once the robot has published its opmodes. False: not yet. */
    private boolean create() {
        OpModeOption[] options = DriverStationSim.getOpModeOptions();
        if (options.length == 0) {
            return false;
        }
        Set<String> seen = new HashSet<>();
        Set<String> repeated = new HashSet<>();
        for (OpModeOption option : options) {
            if (!seen.add(option.name)) {
                repeated.add(option.name);
            }
        }
        String[] names = new String[options.length + 1];
        names[0] = "none";
        for (int i = 0; i < options.length; i++) {
            String name = options[i].name;
            names[i + 1] = repeated.contains(name) ? options[i].getMode() + ": " + name : name;
        }
        m_options = options;
        m_names = names;
        m_opMode = SimDevice.create("SimDS").createEnum("opmode", SimDevice.Direction.INPUT, names, 0);
        System.out.println("SimDS opmodes: " + String.join(" | ", names));
        return true;
    }
}
