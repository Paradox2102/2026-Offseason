package frc.robot.calibration;

import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.RobotState;

import frc.robot.lib.commands.OpModeBindings;
import frc.robot.subsystems.intake.IntakeConstants;
import frc.robot.subsystems.intake.IntakeRack;

/**
 * Intake zero, by hand: the out stop of each side, as the distance from its in stop. The motors
 * never push the rack into a stop (user, 2026-10-25), so the code cannot find the in stop by
 * itself, and a reading taken only at the out stop is the out-stop constant again (the side is
 * re-trued there). A person moves the rack instead, with the robot disabled:
 *
 * <ol>
 *   <li>Pick the opmode: the rack Talons coast (back to brake when another opmode is picked).
 *   <li>Push both sides fully in and hold them. A (or Capture): the in readings.
 *   <li>Let go: gravity slides the rack out to its out stops (help a side that sticks). When it is
 *       still, A (or Capture) again: each out stop = out reading - in reading. They are used at
 *       once, and the readings are shifted so the in stop reads 0.
 *   <li>Y: save.
 * </ol>
 *
 * <p>A side whose result is more than 6 % off the CAD stroke changes nothing (a side not fully in,
 * or not yet at rest). B starts again.
 */
public class IntakeZeroProcedure extends Procedure {
    /** A result this far off the CAD stroke is refused, as a fraction (the robot's are +3 %). */
    private static final double kStrokeTolerance = 0.06;
    private final Calibration m_calibration;
    private final IntakeRack m_rack;
    private double m_inLeft = Double.NaN;
    private double m_inRight = Double.NaN;
    private String m_last = "";

    IntakeZeroProcedure(Calibration calibration, IntakeRack rack) {
        super("Intake zero");
        m_calibration = calibration;
        m_rack = rack;
        m_instructions = "Robot DISABLED (the rack coasts in this opmode). Push both sides fully in and hold: A (or Capture)."
            + " Let go: the rack slides out to its stops. When it is still: A again. B: start again. Y: save";
    }

    @Override
    void bind(CommandGamepad pad, OpModeBindings b) {
        b.onPressAlways(pad.faceDown(), this::capture);
        b.onPressAlways(pad.faceRight(), this::restart);
    }

    @Override
    void opened() {
        restart();
        m_rack.setCoastForHand(true);
    }

    @Override
    void closed() {
        m_rack.setCoastForHand(false);
    }

    @Override
    boolean holdTurret() {
        return false; // nothing runs enabled
    }

    /** Start again: the next capture takes the in readings. */
    public void restart() {
        m_inLeft = Double.NaN;
        m_inRight = Double.NaN;
        m_last = "";
    }

    /** First the in readings, then the out readings and the result. */
    @Override
    public void capture() {
        if (RobotState.isEnabled()) {
            m_last = "Disable the robot first: the rack is moved by hand";
            return;
        }
        if (Double.isNaN(m_inLeft)) {
            m_inLeft = m_rack.reading(true);
            m_inRight = m_rack.reading(false);
            m_last = "In readings taken. Let go; when the rack is still on its out stops, press A again";
            return;
        }
        double left = m_rack.reading(true) - m_inLeft;
        double right = m_rack.reading(false) - m_inRight;
        String bad = check("left", left) + check("right", right);
        if (!bad.isEmpty()) {
            m_last = bad + "nothing changed. B, then start again";
            return;
        }
        m_rack.zeroByHand(m_inLeft, m_inRight, m_inLeft + left, m_inRight + right);
        var data = m_calibration.data();
        data.intakeOutStopLeft = left;
        data.intakeOutStopRight = right;
        m_last = String.format("Out stops now %.4f m (left), %.4f m (right): save with Y", left, right);
        m_inLeft = Double.NaN;
        m_inRight = Double.NaN;
    }

    /** "" if the stroke is plausible, else why not. */
    static String check(String side, double stroke) {
        double off = stroke / IntakeConstants.kRackStroke - 1;
        if (Math.abs(off) > kStrokeTolerance) {
            return String.format("%s moved %.4f m (%+.0f %% of the CAD stroke): ", side, stroke, off * 100);
        }
        return "";
    }

    @Override
    void periodic() {
        m_step = Double.isNaN(m_inLeft) ? "1: hold both sides fully in, press A" : "2: let go, when still press A";
        m_readings[0] = String.format("Readings now: left %.4f m, right %.4f m", m_rack.reading(true), m_rack.reading(false));
        m_readings[1] = Double.isNaN(m_inLeft) ? "In readings: not taken"
            : String.format("In readings: left %.4f m, right %.4f m", m_inLeft, m_inRight);
        m_readings[2] = String.format("Out stops in use: left %.4f m, right %.4f m", m_rack.outStop(true), m_rack.outStop(false));
        m_readings[3] = m_last;
    }
}
