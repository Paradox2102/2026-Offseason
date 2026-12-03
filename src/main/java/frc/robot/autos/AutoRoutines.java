package frc.robot.autos;

import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

import bline.field.FlippingUtil;
import bline.path.Path;
import frc.robot.constants.FieldConstants;
import frc.robot.lib.commands.Cmds;
import frc.robot.lib.util.AlertPublisher;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake.IntakeRack;
import frc.robot.subsystems.intake.IntakeRoller;
import frc.robot.subsystems.shooter.ShotCalculator;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.superstructure.TrenchGuard;

/**
 * The autonomous routines. Each one is an Autonomous opmode in the Driver Station list (see
 * {@link frc.robot.opmodes.OpModes}).
 *
 * <p>BLine follows a path made in the BLine editor (files in deploy/autos/paths). It sends a
 * robot-relative speed every loop; {@link Drive#driveRobotRelative} drives it closed loop.
 *
 * <p>Commands v3: a routine is one coroutine that awaits each step in turn. Each step holds its
 * own mechanisms only while it runs (v2 needed asProxy() for that). A v3 sequence would hold the
 * mechanisms of every step for its whole run, and a path event that needs one of them (the intake)
 * would then interrupt the whole routine.
 */
public class AutoRoutines {
    /*
     * BLine gains, from the BLine tuning guide. Tune in this order, one at a time, with the other
     * two at 0: translation on a 5 m straight path, rotation on a 0-to-90 degree path, then
     * cross-track with the robot started 0.25 m off the line and no pose reset.
     */
    private static final double kTranslationP = 2.0; // m/s per meter of path left
    private static final double kRotationP = 5.0; // rad/s per radian of heading error (1.0 turned 180 degrees in ~5 s; 3.0 trailed a turn by ~55 degrees)
    private static final double kCrossTrackP = 0.2; // m/s per meter off the line (6.0 made the robot snake)

    /** The routine every list starts with. */
    public static final String kDoNothing = "Do nothing";

    private final Drive m_drive;
    private final FollowPath m_follower;
    private final AutoEvents m_events = new AutoEvents();
    /** Routine bodies by name, in the order of the Driver Station list. */
    private final Map<String, Supplier<Command>> m_routines = new LinkedHashMap<>();

    /** No ball sensor: a shoot event feeds this long, seconds (Match Options on the DS). */
    private DoubleSupplier m_shootTime = () -> 2.5;
    /** Wait this long before the first move, seconds (Match Options on the DS). */
    private DoubleSupplier m_startDelay = () -> 0.0;
    private final Command m_intakeEvent;
    private final Command m_prepareEvent;
    private final Command m_shootEvent;
    private final Superstructure m_superstructure;
    private int m_intakeEvents = 0;
    private int m_shootEvents = 0;
    private double m_routineStart = Double.NaN;
    private final IntakeRack m_rack;
    private double m_routineTime = Double.NaN;
    /** Loops the trench brake held the robot, this routine. */
    private int m_trenchBrakes = 0;
    private boolean m_brakeHolding = false;
    private double m_lastShotStart = Double.NaN;
    /** Longest wait for the intake at the start: it takes ~0.45 s; this leaves room for a slow push. */
    private static final double kIntakeWait = 2.0;
    /** The trench brake holds with the intake not out this long: the intake is stuck, seconds. */
    private static final double kStuckTime = 0.5;
    private final Alert m_noTrenchAlert = AlertPublisher.create("Health", "auto-no-trench",
        "Auto: the intake was not fully out at the start, so the robot did not drive under the trench;"
            + " it backed off and shoots from the alliance zone", Level.HIGH);

    public AutoRoutines(Drive drive, IntakeRack rack, IntakeRoller roller, Superstructure superstructure) {
        m_drive = drive;
        m_rack = rack;
        m_superstructure = superstructure;

        /*
         * Events: a path can name an event at a point along it ("event_trigger" in the path file).
         * When the robot passes that point, the auto starts the command registered for that name
         * (see AutoEvents). It keeps running after the path ends, until the auto ends.
         */
        Command intakeParts = Command.sequence(rack.extend(), roller.runIn()).named("Auto Intake Parts");
        m_intakeEvent = Cmds.before("Auto Intake", () -> m_intakeEvents++, intakeParts);
        m_prepareEvent = Cmds.wrap("Auto Prepare", superstructure.prepare(), () -> {}, () -> {});
        // Shoot on the move: from where the path says, once the robot is in our zone (outside it a
        // shot is a pass), until it is near a trench (there the trench rule stops the feed and
        // puts the hood down anyway).
        Command shootInZone = Command.noRequirements(coroutine -> {
            coroutine.waitUntil(() -> ShotCalculator.inOurZone(drive.getPose(), Drive.isRedAlliance()));
            countShot();
            coroutine.awaitAny(m_events.viaRoot(superstructure.shoot()),
                Command.waitUntil(superstructure::isNearTrench).named("Near Trench"));
        }).named("Auto Shoot");
        m_shootEvent = shootInZone;
        m_events.register("intake", m_intakeEvent);
        m_events.register("prepare", m_prepareEvent);
        m_events.register("shoot", m_shootEvent);

        // BLine flips a red path by turning it 180 degrees about the field center. Use the size
        // of the field we play on (its default is the welded field, 2-3 cm bigger than AndyMark).
        FlippingUtil.fieldSizeX = FieldConstants.kFieldLength;
        FlippingUtil.fieldSizeY = FieldConstants.kFieldWidth;

        m_follower = new FollowPath(
            drive,
            drive::getPose, // live: BLine reads the pose right after its reset
            drive::resetPose,
            drive::getRobotVelocity, // measured, robot-relative
            this::driveWithTrenchBrake,
            () -> new PIDController[] {
                new PIDController(kTranslationP, 0, 0),
                new PIDController(kRotationP, 0, 0),
                new PIDController(kCrossTrackP, 0, 0)},
            Drive::isRedAlliance,
            Telemetry.getTable("Auto/BLine"),
            m_events);

        add(kDoNothing, () -> Cmds.none(kDoNothing));
        /*
         * Right trench, two bump trips (user, 2026-10-22). Start in the right trench lane, on the
         * starting line (a robot must start overlapping it: x 3.98-4.03), the intake facing the
         * alliance wall, 0.23 m short of the trench arm. The intake goes out first and the robot
         * waits for it: only with it out is the robot low enough for the trench. Back through the
         * trench (intake trailing), turn once clear of it, sweep the center line with the intake
         * leading, back over the right bump and shoot. Out over the bump again for a tighter
         * sweep, back over the bump, and shoot until auto ends. On each bump crossing the
         * "prepare" event spins up the flywheel and raises the hood, so the shot is ready when
         * the robot stops. The robot stops to shoot: shoot-on-the-move stays off until the time
         * of flight is measured.
         *
         * The robot stays off both center lines (user): never fully across the center line
         * (x 8.27) to the other alliance, and below the long center line (y 4.03), where our
         * partner's auto runs.
         */
        add("Right trench + bump x2", () -> trenchAndBump("right"));
        /*
         * The same route on the left (high-y) side: the right paths mirrored about the long
         * center line (tools/mirror-paths.py writes left-trench-*.json from right-trench-*.json;
         * edit the right ones and run it).
         */
        add("Left trench + bump x2", () -> trenchAndBump("left"));
        /*
         * Trench twice, shooting on the move (user, 2026-10-22). Out through the trench and sweep
         * our quadrant as above, back over the bump, and shoot while driving a slow loop in our
         * zone toward the trench (the "shoot" event; the feed stops by itself near the trench).
         * Out through the trench again, intake leading, a second sweep, back over the bump, and
         * shoot on the same loop again; stop short of the trench and shoot what is left.
         */
        add("Right trench x2, shoot on the move", () -> trenchShootOnTheMove("right"));
        add("Left trench x2, shoot on the move", () -> trenchShootOnTheMove("left"));
    }

    /** The Match Options on the DS: start delay and shoot time, seconds. */
    public void setOptions(DoubleSupplier startDelay, DoubleSupplier shootTime) {
        m_startDelay = startDelay;
        m_shootTime = shootTime;
    }

    private void add(String name, Supplier<Command> routine) {
        m_routines.put(name, routine);
    }

    /** The routine names, in the order of the Driver Station list ("Do nothing" first). */
    public List<String> names() {
        return new ArrayList<>(m_routines.keySet());
    }

    /**
     * The command for the routine {@code name}, to schedule when auto starts: the start delay,
     * then the routine, with its path events. It runs until the auto ends (the opmode cancels it).
     */
    public Command routine(String name) {
        var body = m_routines.get(name);
        if (body == null) {
            throw new IllegalArgumentException("No auto routine \"" + name + "\"");
        }
        Command steps = Command.noRequirements(coroutine -> {
            m_noTrenchAlert.set(false);
            m_trenchBrakes = 0;
            m_routineStart = Timer.getTimestamp();
            m_routineTime = Double.NaN;
            m_intakeEvents = 0;
            m_shootEvents = 0;
            m_lastShotStart = Double.NaN;
            double delay = Math.max(0, m_startDelay.getAsDouble());
            if (delay > 0) {
                coroutine.wait(Seconds.of(delay));
            }
            coroutine.await(body.get());
            m_routineTime = Timer.getTimestamp() - m_routineStart;
        }).whenCanceled(() -> m_routineTime = Timer.getTimestamp() - m_routineStart).named(name + " Steps");
        return m_events.root(name, steps, m_drive);
    }

    /** The path events (tests). */
    public AutoEvents events() {
        return m_events;
    }

    /**
     * The path follower's output, with the trench brake: if the robot could not stop before a
     * trench arm and is not yet low enough (intake out, hood down), it stops (and turns only)
     * until it is. So a path can start fast while the intake goes out, and slows only if the
     * intake is late. Checked on both the measured and the asked-for velocity.
     */
    private void driveWithTrenchBrake(ChassisVelocities robotVelocity) {
        var heading = m_drive.getPose().getRotation();
        boolean approach = TrenchGuard.mustBrake(m_drive.getPose(), m_drive.getFieldVelocity())
            || TrenchGuard.mustBrake(m_drive.getPose(), robotVelocity.toFieldRelative(heading));
        if (approach) {
            // The path heads under the arm: hood down now, also while the brake holds the robot.
            m_superstructure.setTrenchApproach();
        }
        boolean brake = approach && !m_superstructure.isTrenchSafe();
        m_trenchBrakes += brake ? 1 : 0;
        m_brakeHolding = brake;
        Telemetry.log("Auto/Trench Brake", brake);
        m_drive.driveRobotRelative(brake ? new ChassisVelocities(0, 0, robotVelocity.omega) : robotVelocity);
    }

    /** Call every loop. */
    public void periodic() {
        Telemetry.log("Auto/Routine Time s", m_routineTime);
        Telemetry.log("Auto/Intake Events", m_intakeEvents);
        Telemetry.log("Auto/Shots", m_shootEvents);
        Telemetry.log("Auto/Last Shot Start s", m_lastShotStart);
        Telemetry.log("Auto/Event Problem", m_events.lastProblem());
    }

    /** For the sim test: how long the last routine took (NaN while one runs), and the event counts. */
    public String status() {
        return String.format("routine %.1f s, %d intake events, %d shots, last shot started at %.1f s, trench brake %d loops",
            m_routineTime, m_intakeEvents, m_shootEvents, m_lastShotStart, m_trenchBrakes);
    }

    private void countShot() {
        m_shootEvents++;
        m_lastShotStart = Timer.getTimestamp() - m_routineStart;
    }

    /** Shoot until auto ends. */
    private void shoot(Coroutine coroutine) {
        countShot();
        coroutine.await(m_events.viaRoot(m_superstructure.shoot()));
    }

    /** Shoot for the Match Options' shoot time (no ball sensor). */
    private void shootFor(Coroutine coroutine) {
        countShot();
        coroutine.awaitAny(m_events.viaRoot(m_superstructure.shoot()),
            Command.waitFor(Seconds.of(m_shootTime.getAsDouble())).named("Shoot Time"));
    }

    /**
     * The trench + bump route on one side ("right" or "left"): pose on the starting line, wait
     * for the intake (the robot fits under the trench only with it out), path 1, shoot, path 2,
     * shoot until auto ends.
     *
     * <p>If the intake is not fully out after {@link #kIntakeWait} (a side blocked, or a Talon
     * that does not answer), the robot must not go under the trench arm. It backs 0.65 m away
     * from the trench, along its lane (the fallback path), and shoots: the shot keeps the intake
     * going out and feeds once it is out, so the preload can still score.
     */
    private Command trenchAndBump(String side) {
        return Command.noRequirements(coroutine -> {
            startAt(side + "-trench-1");
            waitForIntake(coroutine);
            if (m_rack.isExtended()) {
                coroutine.await(follow(side + "-trench-1"));
                shootFor(coroutine);
                coroutine.await(follow(side + "-trench-2"));
                shoot(coroutine); // until auto ends
            } else {
                noTrenchFallback(coroutine, side);
            }
        }).named("Trench + bump " + side);
    }

    /**
     * The double trench route, shooting on the move ("right" or "left"): pose on the starting
     * line, then at once path 1 (out, sweep, back, shoot on the move, out again) while the intake
     * goes out, path 2 (sweep, back, shoot on the move), then shoot what is left until auto ends.
     * The trench brake ({@link #driveWithTrenchBrake}) keeps the robot out from under the arm
     * until the intake is out, so the start need not wait for it. If the intake is still not
     * out after {@link #kIntakeWait} while the brake holds the robot (for {@link #kStuckTime}: a
     * rack going back out after a pack takes a moment), the trench is given up: back off along the
     * lane and shoot.
     */
    private Command trenchShootOnTheMove(String side) {
        Command route = Command.noRequirements(coroutine -> {
            coroutine.awaitAll(m_events.viaRoot(m_rack.extend()), follow(side + "-trench-sotm-1"));
            // Path 1 ends stopped in the lane, and path 2 goes straight under the arm from there:
            // end the shot now, so the hood comes down while the robot is stopped. The trench
            // guard's own "near" comes only as path 2 starts, and the trench brake then held the
            // robot ~0.25 s for the hood.
            coroutine.scheduler().cancel(m_shootEvent);
            coroutine.await(follow(side + "-trench-sotm-2"));
            shoot(coroutine); // until auto ends
        }).named("Trench SOTM route " + side);
        Command stuck = Command.noRequirements(coroutine -> {
            var stuckFor = new Debouncer(kStuckTime, DebounceType.RISING);
            coroutine.wait(Seconds.of(kIntakeWait));
            stuckFor.calculate(false);
            coroutine.waitUntil(() -> stuckFor.calculate(m_brakeHolding && !m_rack.isExtended()));
        }).named("Trench SOTM stuck " + side);
        return Command.noRequirements(coroutine -> {
            startAt(side + "-trench-sotm-1");
            coroutine.awaitAny(route, stuck);
            m_noTrenchAlert.set(true);
            coroutine.await(follow(side + "-trench-sotm-fallback"));
            shoot(coroutine); // until auto ends
        }).named("Trench x2 SOTM " + side);
    }

    /** Intake out, and wait until it is fully out (or {@link #kIntakeWait}). */
    private void waitForIntake(Coroutine coroutine) {
        Command extendAndWait = Command.noRequirements(inner -> {
            inner.await(m_events.viaRoot(m_rack.extend()));
            inner.waitUntil(m_rack::isExtended);
        }).named("Wait For Intake");
        coroutine.awaitAny(extendAndWait, Command.waitFor(Seconds.of(kIntakeWait)).named("Intake Wait Limit"));
    }

    /** The intake did not get out: back away from the trench along the lane and shoot. */
    private void noTrenchFallback(Coroutine coroutine, String side) {
        m_noTrenchAlert.set(true);
        coroutine.await(follow(side + "-trench-fallback"));
        shoot(coroutine); // until auto ends
    }

    /** Set the pose to a path's first point (flipped for red), without moving. */
    private void startAt(String pathName) {
        var path = new Path(pathName).setFlipped(Drive.isRedAlliance());
        m_drive.resetPose(path.getStartPose());
    }

    /** Follow one path (no pose reset: {@link #startAt} sets the pose). */
    private Command follow(String pathName) {
        return m_follower.follow(pathName, new Path(pathName), false);
    }
}
