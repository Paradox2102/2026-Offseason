package frc.robot.ds;

import java.util.function.Supplier;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.driverstation.GenericHID.SupportedOutput;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

/**
 * Rumble and light on the driver's gamepad (see {@link FeedbackLogic} for when). A gamepad that
 * has no rumble or no light ignores that part.
 */
public class DriverFeedback {
    private final Gamepad m_gamepad;
    private final Supplier<FeedbackLogic.Inputs> m_inputs;
    private final FeedbackLogic m_logic = new FeedbackLogic();
    private FeedbackLogic.Light m_sentLight = null;

    public DriverFeedback(Gamepad gamepad, Supplier<FeedbackLogic.Inputs> inputs) {
        m_gamepad = gamepad;
        m_inputs = inputs;
    }

    /** Call every loop. */
    public void update() {
        var out = m_logic.update(Timer.getTimestamp(), m_inputs.get());
        var supported = m_gamepad.getSupportedOutputs();
        if (supported.contains(SupportedOutput.RUMBLE)) {
            m_gamepad.setRumble(RumbleType.LEFT_RUMBLE, out.rumble());
            m_gamepad.setRumble(RumbleType.RIGHT_RUMBLE, out.rumble());
        }
        if (supported.contains(SupportedOutput.RGB_LED) && out.light() != m_sentLight) {
            m_gamepad.setLeds(out.light().r, out.light().g, out.light().b);
            m_sentLight = out.light();
        }
        Telemetry.log("Driver Feedback/Rumble", out.rumble());
        Telemetry.log("Driver Feedback/Light", out.light().name());
    }
}
