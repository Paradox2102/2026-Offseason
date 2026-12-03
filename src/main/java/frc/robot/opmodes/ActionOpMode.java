package frc.robot.opmodes;

import java.util.function.Supplier;
import org.wpilib.command3.Command;

/**
 * A pit or tuning action (Utility): enable to run it, disable to stop it. These were Elastic
 * buttons with Commands v2.
 */
public class ActionOpMode extends BaseOpMode {
    private final Supplier<Command> m_action;

    public ActionOpMode(Supplier<Command> action) {
        m_action = action;
    }

    @Override
    protected Command enabledCommand() {
        return m_action.get();
    }
}
