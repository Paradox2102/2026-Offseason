package frc.robot.calibration;

import org.wpilib.command3.button.CommandGamepad;
import frc.robot.lib.commands.OpModeBindings;

/**
 * One calibration procedure: its step, its instructions and its readings for the dashboard, and
 * its test gamepad buttons. Each button calls a public method, so the sim test can do the same
 * without a gamepad.
 */
public abstract class Procedure {
    private final String m_name;
    protected String m_step = "";
    protected String m_instructions = "";
    protected final String[] m_readings = {"", "", "", ""};

    protected Procedure(String name) {
        m_name = name;
    }

    public String name() {
        return m_name;
    }

    public String step() {
        return m_step;
    }

    public String instructions() {
        return m_instructions;
    }

    public String reading(int i) {
        return m_readings[i];
    }

    /**
     * Bind the test gamepad. Called when this procedure's opmode is picked on the Driver Station;
     * the bindings end with the opmode.
     */
    abstract void bind(CommandGamepad pad, OpModeBindings b);

    /** Each loop while picked: the step and the readings. */
    void periodic() {}

    /** The dashboard's Capture button (Utility mode only). */
    public void capture() {}

    /**
     * While this procedure is picked and the robot is enabled, Calibration holds the turret still
     * instead of letting it aim at the hub. False: the procedure aims or moves the turret itself.
     */
    /** Its opmode was picked. */
    void opened() {}

    /** Its opmode was closed. */
    void closed() {}

        boolean holdTurret() {
        return true;
    }

    /**
     * A command of this procedure's own to run while its opmode is enabled, or null. (The turret
     * hold for {@link #holdTurret()} procedures comes from {@link Calibration}.)
     */
    org.wpilib.command3.Command enabledCommand() {
        return null;
    }

    /** Y saves the file (SysId uses Y for a test). */
    boolean saveWithY() {
        return true;
    }
}
