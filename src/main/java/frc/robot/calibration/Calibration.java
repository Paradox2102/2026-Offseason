package frc.robot.calibration;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.RobotState;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

import frc.robot.lib.util.AlertPublisher;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake.IntakeRack;
import frc.robot.subsystems.shooter.Feeder;
import frc.robot.subsystems.shooter.Flywheel;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.Turret;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.lib.commands.AlwaysLoop;
import frc.robot.lib.commands.Cmds;
import frc.robot.lib.commands.OpModeBindings;

/**
 * The calibration tool: procedures that measure what only the robot can give (shot table, steer,
 * turret, intake and hood zero, feed speeds), and the file that keeps the results
 * ({@link CalibrationStore}). The values in the file are used over the constants from boot on.
 *
 * <p>Each procedure is a Utility opmode in the Driver Station list (group "Calibration"); its step,
 * instructions and readings show on the DS display and on the Elastic tab "Calibration", where
 * the typed values, Capture and Save are. The test gamepad (port 2) works for the procedure whose
 * opmode is picked. Y saves (not in SysId, which uses Y).
 */
public class Calibration {
    private static CalibrationStore s_store;
    private static CalibrationData s_data;
    private static String s_loadProblem = null;

    private final List<Procedure> m_procedures = new ArrayList<>();
    private final CommandGamepad m_pad;
    private final Turret m_turret;
    private final Alert m_fileAlert = AlertPublisher.create("Health", "calibration/file", "", Level.MEDIUM);
    private final SysIdProcedure m_sysId;
    /** The angle the turret holds while a procedure that does not aim is picked, rotations. */
    private double m_turretHoldRot = 0;
    /** The procedure whose opmode is picked, or null. */
    private Procedure m_selected;
    private String m_message = "";

    /**
     * The measured values, loaded from the file the first time (at boot, before the subsystems are
     * built). A missing file: none (the constants). A file that cannot be read: none, and an alert.
     */
    public static synchronized CalibrationData get() {
        if (s_data == null) {
            s_store = new CalibrationStore(CalibrationStore.defaultPath());
            try {
                s_data = s_store.load();
                System.out.println("Calibration: " + (s_store.exists() ? "loaded " + s_store.path() : "no file at "
                    + s_store.path() + ", constants only"));
                String lines = s_data.javaLines();
                if (!lines.isEmpty()) {
                    System.out.print(lines);
                }
            } catch (IOException | RuntimeException e) {
                s_data = new CalibrationData();
                s_loadProblem = "Calibration file " + s_store.path() + " not read (" + e.getMessage() + "): constants in use";
                System.out.println(s_loadProblem);
            }
        }
        return s_data;
    }

    public Calibration(CommandGamepad pad, Drive drive, Turret turret, Hood hood, Flywheel flywheel, Feeder feeder,
                       IntakeRack rack, Superstructure superstructure) {
        m_pad = pad;
        m_turret = turret;
        add(new ShotTableProcedure(this, superstructure, flywheel, hood));
        add(new SteerZeroProcedure(this, drive));
        add(new TurretZeroProcedure(this, turret));
        add(new IntakeZeroProcedure(this, rack));
        add(new HoodZeroProcedure(this, hood));
        add(new FeederProcedure(this, feeder, flywheel, superstructure));
        m_sysId = add(new SysIdProcedure(drive));
        AlwaysLoop.dashboardButton("Calibration/Capture", this::capture);
        AlwaysLoop.dashboardButton("Calibration/Save", this::save);
        get();
        m_fileAlert.setText(s_loadProblem == null ? "" : s_loadProblem);
        m_fileAlert.set(s_loadProblem != null);
    }

    private <T extends Procedure> T add(T procedure) {
        m_procedures.add(procedure);
        return procedure;
    }

    /** The procedures, in the order of the Driver Station list. */
    public List<Procedure> procedures() {
        return List.copyOf(m_procedures);
    }

    /**
     * Its opmode was picked: this procedure is the one the readings, Capture and Save are for, and
     * the test gamepad drives it. The bindings end with the opmode.
     */
    public void open(Procedure procedure, OpModeBindings bindings) {
        m_selected = procedure;
        m_message = "";
        procedure.opened();
        procedure.bind(m_pad, bindings);
        if (procedure.saveWithY()) {
            bindings.onPressAlways(m_pad.faceUp(), this::save);
        }
    }

    /** Its opmode was closed. */
    public void close(Procedure procedure) {
        procedure.closed();
        if (m_selected == procedure) {
            m_selected = null;
        }
    }

    /**
     * What runs while the procedure's opmode is enabled: in Utility mode the turret's default
     * command still aims at the hub, so the procedures that do not shoot hold it still; others
     * may have their own command. Null: nothing.
     */
    public Command enabledCommand(Procedure procedure) {
        if (procedure.holdTurret()) {
            return Cmds.before("Calibration Turret Hold", () -> m_turretHoldRot = m_turret.getPosition(),
                m_turret.track(() -> m_turretHoldRot));
        }
        return procedure.enabledCommand();
    }

    /** The values to change and save. */
    public CalibrationData data() {
        return get();
    }

    /** The dashboard's Capture button: the picked procedure's main action. */
    public void capture() {
        if (!RobotState.isUtility() || m_selected == null) {
            m_message = "Capture works only in a Calibration opmode (Utility)";
            return;
        }
        m_selected.capture();
    }

    /** Write the file (a backup of the old one first) and print the values. */
    public boolean save() {
        if (!RobotState.isUtility()) {
            m_message = "Save works only in Utility mode";
            return false;
        }
        get();
        try {
            var backup = s_store.save(s_data);
            m_message = "Saved " + s_store.path() + (backup == null ? "" : " (old file kept as " + backup.getFileName() + ")");
            System.out.println("Calibration: " + m_message + ". Values, to put in the code:");
            System.out.print(s_data.javaLines());
            return true;
        } catch (IOException | RuntimeException e) {
            m_message = "NOT saved: " + e.getMessage();
            System.out.println("Calibration: " + m_message);
            return false;
        }
    }

    /** Sim test: pick a procedure without the Driver Station (no gamepad bindings). */
    public void select(String name) {
        for (var p : m_procedures) {
            if (p.name().equals(name)) {
                m_selected = p;
            }
        }
    }

    /** The procedure whose opmode is picked, or null. */
    public Procedure selected() {
        return m_selected;
    }

    /** The last Capture/Save message. */
    public String message() {
        return m_message;
    }

    /** Sim test: the procedure of this class. */
    public <T extends Procedure> T procedure(Class<T> type) {
        return m_procedures.stream().filter(type::isInstance).map(type::cast).findFirst().orElseThrow();
    }

    /** Call every loop. */
    public void periodic() {
        Telemetry.log("Calibration/Utility Mode", RobotState.isUtility());
        Telemetry.log("Calibration/Procedure", m_selected == null ? "" : m_selected.name());
        if (m_selected == null) {
            Telemetry.log("Calibration/Step", "Pick a Calibration opmode (Utility) on the Driver Station");
            Telemetry.log("Calibration/Instructions", "");
            for (int i = 0; i < 4; i++) {
                Telemetry.log("Calibration/Reading " + (i + 1), "");
            }
        } else {
            m_selected.periodic();
            Telemetry.log("Calibration/Step", m_selected.step());
            Telemetry.log("Calibration/Instructions", m_selected.instructions());
            for (int i = 0; i < 4; i++) {
                Telemetry.log("Calibration/Reading " + (i + 1), m_selected.reading(i));
            }
        }
        Telemetry.log("Calibration/Message", m_message);
        Telemetry.log("Drive/SysId Routine", m_sysId.routine().name());
    }
}
