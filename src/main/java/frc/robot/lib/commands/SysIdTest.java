package frc.robot.lib.commands;

import java.util.function.Consumer;
import java.util.function.DoubleConsumer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.sysid.SysIdRoutineLog.State;
import org.wpilib.system.Timer;

/**
 * One SysId test as a Commands v3 command (WPILib's SysIdRoutine is Commands v2 only).
 *
 * <p>Same behavior as v2's SysIdRoutine: a quasistatic test ramps the output up at
 * {@code rampPerSecond}, a dynamic test steps it to {@code step}; reverse uses the negative.
 * The test ends after {@code timeout} seconds or when it is canceled (release the button). At the
 * end the output goes to 0 and the state "none" is logged. The output and state go to the
 * consumers (the drive logs them to the hoot file; the SysId tool reads them from there).
 */
public final class SysIdTest {
    /** v2's default quasistatic ramp, output units per second. */
    public static final double kDefaultRamp = 1.0;
    /** v2's default dynamic step, output units. */
    public static final double kDefaultStep = 7.0;
    /** v2's default time limit, seconds. */
    public static final double kDefaultTimeout = 10.0;

    public enum Direction { FORWARD, REVERSE }

    private final double m_rampPerSecond;
    private final double m_step;
    private final double m_timeout;
    private final DoubleConsumer m_output;
    private final Consumer<String> m_stateLog;
    private final Mechanism m_mechanism;

    /**
     * @param rampPerSecond quasistatic ramp (NaN: the default, 1 per second)
     * @param step dynamic step (NaN: the default, 7)
     * @param output applies the output (volts, or what the routine uses as "volts")
     * @param stateLog logs the test state ("quasistatic-forward", ..., "none")
     */
    public SysIdTest(double rampPerSecond, double step, DoubleConsumer output, Consumer<String> stateLog,
                     Mechanism mechanism) {
        m_rampPerSecond = Double.isNaN(rampPerSecond) ? kDefaultRamp : rampPerSecond;
        m_step = Double.isNaN(step) ? kDefaultStep : step;
        m_timeout = kDefaultTimeout;
        m_output = output;
        m_stateLog = stateLog;
        m_mechanism = mechanism;
    }

    /** The output this test asks for, {@code elapsed} seconds after it started. */
    public double outputAt(boolean dynamic, Direction direction, double elapsed) {
        double sign = direction == Direction.FORWARD ? 1 : -1;
        return sign * (dynamic ? m_step : m_rampPerSecond * elapsed);
    }

    public static State state(boolean dynamic, Direction direction) {
        if (dynamic) {
            return direction == Direction.FORWARD ? State.DYNAMIC_FORWARD : State.DYNAMIC_REVERSE;
        }
        return direction == Direction.FORWARD ? State.QUASISTATIC_FORWARD : State.QUASISTATIC_REVERSE;
    }

    public Command command(String name, boolean dynamic, Direction direction) {
        Runnable stop = () -> {
            m_output.accept(0);
            m_stateLog.accept(State.NONE.toString());
        };
        return Command.requiring(m_mechanism).executing(coroutine -> {
            double start = Timer.getTimestamp();
            String state = state(dynamic, direction).toString();
            double elapsed = 0;
            while (elapsed < m_timeout) {
                m_output.accept(outputAt(dynamic, direction, elapsed));
                m_stateLog.accept(state);
                coroutine.yield();
                elapsed = Timer.getTimestamp() - start;
            }
            stop.run();
        }).whenCanceled(stop).named(name);
    }
}
