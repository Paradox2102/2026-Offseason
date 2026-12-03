package frc.robot.opmodes;

import org.wpilib.command3.Command;

import frc.robot.RobotContainer;
import frc.robot.calibration.Calibration;
import frc.robot.calibration.Procedure;

/**
 * One calibration procedure (Utility). Its step, instructions and readings show on the Driver
 * Station display and on the Elastic "Calibration" tab; the test gamepad (port 2) runs it. The
 * driver's gamepad drives as in teleop (Commands v2 bound it in every mode).
 */
public class CalibrationOpMode extends BaseOpMode {
    private final Calibration m_calibration;
    private final Procedure m_procedure;

    public CalibrationOpMode(RobotContainer container, Procedure procedure) {
        m_calibration = container.getCalibration();
        m_procedure = procedure;
        m_calibration.open(procedure, m_bindings);
        container.bindDriver(m_bindings);
    }

    @Override
    protected Command enabledCommand() {
        return m_calibration.enabledCommand(m_procedure);
    }

    @Override
    protected void onClose() {
        m_calibration.close(m_procedure);
    }
}
