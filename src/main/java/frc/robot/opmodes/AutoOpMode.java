package frc.robot.opmodes;

import org.wpilib.command3.Command;

import frc.robot.RobotContainer;

/**
 * One auto routine (see {@link frc.robot.autos.AutoRoutines}). At enable it starts the routine,
 * after the Match Options' auto delay. The routine and its path events end when auto ends.
 */
public class AutoOpMode extends BaseOpMode {
    private final RobotContainer m_container;
    private final String m_routine;

    public AutoOpMode(RobotContainer container, String routine) {
        m_container = container;
        m_routine = routine;
    }

    @Override
    protected void onStart() {
        if (m_container.getFuelSim() != null) {
            m_container.getFuelSim().reset(); // a match starts with the staged fuel and the preload
        }
    }

    @Override
    protected Command enabledCommand() {
        return m_container.getAutos().routine(m_routine);
    }
}
