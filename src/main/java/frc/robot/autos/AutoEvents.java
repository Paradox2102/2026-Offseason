package frc.robot.autos;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.LinkedHashMap;
import java.util.Map;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

import bline.following.FollowerSession;
import frc.robot.lib.commands.Cmds;

/**
 * Path events: a path names an event at a point along it ("event_trigger" in the path file).
 * When the robot passes that point, {@link FollowPath} queues the name here, and the auto's root
 * command starts the command registered for it.
 *
 * <p>Commands v3: a command started by another command is its child, and a child ends with its
 * parent. The events are started by the auto's root command (not by the path command), so they
 * keep running after their path ends, and they end with the auto. Commands v2 needed a
 * cancelEvents() call at the end of auto for the same result.
 *
 * <p>Every command of an auto that needs a mechanism must be a direct child of the root: the
 * events, and the routine's own steps through {@link #viaRoot}. Commands v3 (alpha-7) resolves a
 * conflict by cancelling the highest ancestor of the old command that the new command does not
 * share. For a step deep in the routine against an event, that ancestor is the auto root itself,
 * so the whole auto ended at its first shot. Between two children of the root, the conflict ends
 * only the old child (as {@code asProxy()} did in Commands v2).
 */
public final class AutoEvents {
    private final Map<String, Command> m_commands = new LinkedHashMap<>();
    private String m_lastProblem = "";
    /**
     * What the root must start, in the order it was asked: a path event (a name) or a routine
     * step (see {@link #viaRoot}). One queue keeps the order: an event the path passed after a
     * step started takes the mechanism from the step, as it did in Commands v2.
     */
    private final ArrayDeque<Entry> m_pending = new ArrayDeque<>();

    /** An event name, or a step and its flag that is set once it is started. */
    private record Entry(String event, Command step, boolean[] forked) {}

    /** The command to start for the event {@code name}. */
    public void register(String name, Command command) {
        m_commands.put(name, command);
    }

    /** The command registered for {@code name}, or null. */
    public Command get(String name) {
        return m_commands.get(name);
    }

    /** For a {@link FollowPath}: what it calls when the robot passes an event. */
    public FollowerSession.EventRun begin() {
        return new FollowerSession.EventRun() {
            @Override
            public void enqueue(String name) {
                m_pending.addLast(new Entry(name, null, null));
            }

            @Override
            public void cancel() {
                // The path ended: events it already passed still start (as in BLine's v2
                // command); there is nothing of its own to drop.
            }
        };
    }

    /** Events and steps queued and not yet started (tests). */
    public int pendingCount() {
        return m_pending.size();
    }

    /** The last event that could not start, or "". */
    public String lastProblem() {
        return m_lastProblem;
    }

    /**
     * The commands of the queued events, in order, and empties the queue. An event with no command
     * is skipped (and reported).
     */
    public List<Command> take() {
        List<Command> commands = new ArrayList<>();
        for (Entry entry : takeEntries()) {
            if (entry.event() != null) {
                Command command = eventCommand(entry.event());
                if (command != null) {
                    commands.add(command);
                }
            }
        }
        return commands;
    }

    /** Everything queued, in order, and empties the queue. */
    private List<Entry> takeEntries() {
        List<Entry> entries = new ArrayList<>(m_pending);
        m_pending.clear();
        return entries;
    }

    /** The command for an event name, or null (reported). */
    private Command eventCommand(String name) {
        Command command = m_commands.get(name);
        if (command == null) {
            m_lastProblem = "no command for event \"" + name + "\"";
            System.out.println("Auto: " + m_lastProblem);
        }
        return command;
    }

    /**
     * A routine step that needs a mechanism: the root starts {@code command} as its own child, and
     * this command waits until it ends (and cancels it if this command is canceled). It works only
     * inside an auto {@link #root}.
     */
    public Command viaRoot(Command command) {
        boolean[] forked = {false};
        Scheduler[] scheduler = {null};
        return Command.noRequirements(coroutine -> {
            forked[0] = false;
            Scheduler s = coroutine.scheduler();
            scheduler[0] = s;
            m_pending.addLast(new Entry(null, command, forked));
            coroutine.waitUntil(() -> forked[0]);
            // Since WPILib 2027 alpha 8 the condition is checked while this command is parked, and
            // a parked coroutine throws on coroutine.scheduler(): use the scheduler taken above.
            coroutine.waitUntil(() -> !s.isScheduledOrRunning(command));
        }).whenCanceled(() -> {
            m_pending.removeIf(e -> e.forked() == forked);
            if (scheduler[0] != null) {
                scheduler[0].cancel(command);
            }
        }).named(command.name() + " (auto root)");
    }

    /** Start each queued event and routine step, in order, as a child of the root. */
    private void dispatch(Coroutine root) {
        for (Entry entry : takeEntries()) {
            if (entry.event() != null) {
                Command command = eventCommand(entry.event());
                if (command != null) {
                    start(root, command, "event");
                }
            } else {
                start(root, entry.step(), "step");
                entry.forked()[0] = true;
            }
        }
    }

    private void start(Coroutine root, Command command, String kind) {
        var result = root.fork(command);
        if (!result.successful()) {
            m_lastProblem = kind + " \"" + command.name() + "\" did not start: " + result.getFailedCommands();
            System.out.println("Auto: " + m_lastProblem);
        }
    }

    /**
     * The root of an auto routine: runs {@code routine} and starts the path events, until the auto
     * ends (the opmode cancels it). It holds only {@code holds} (the drive: so the teleop drive
     * does not take the drive between two paths; Commands v2 did the same). The routine's other
     * steps and the events each hold their own mechanisms only while they run.
     */
    public Command root(String name, Command routine, Mechanism... holds) {
        return Cmds.body(coroutine -> {
            // An event that cannot start must not end the auto (the default for a failed fork).
            coroutine.setCancelOnForkFailure(false);
            m_pending.clear();
            m_lastProblem = "";
            coroutine.fork(routine);
            while (true) {
                dispatch(coroutine);
                coroutine.yield();
            }
        }, holds).whenCanceled(() -> {
            m_pending.clear();
        }).named(name);
    }
}
