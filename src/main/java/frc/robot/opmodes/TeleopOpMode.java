package frc.robot.opmodes;

import frc.robot.RobotContainer;
import frc.robot.commands.DriveCommands;

/**
 * Driver control. "Match" drives at full speed; "Practice" at half speed (drive and turn), for new
 * drivers and tight spaces. The controls are the same: see {@link RobotContainer#bindDriver}.
 */
public class TeleopOpMode extends BaseOpMode {
    private final double m_speedScale;

    public TeleopOpMode(RobotContainer container, double speedScale) {
        m_speedScale = speedScale;
        container.bindDriver(m_bindings);
    }

    @Override
    protected void onStart() {
        DriveCommands.setSpeedScale(m_speedScale);
    }
}
