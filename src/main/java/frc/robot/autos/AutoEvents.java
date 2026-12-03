package frc.robot.autos;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.LinkedHashMap;
import java.util.Map;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;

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
 */
public final class AutoEvents {
    private final Map<String, Command> m_commands = new LinkedHashMap<>();
    private final ArrayDeque<String> m_pending = new ArrayDeque<>();
    private String m_lastProblem = "";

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
                m_pending.addLast(name);
            }

            @Override
            public void cancel() {
                // The path ended: events it already passed still start (as in BLine's v2
                // command); there is nothing of its own to drop.
            }
        };
    }

    /** Names queued and not yet started (tests). */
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
        for (String name : m_pending) {
            Command command = m_commands.get(name);
            if (command == null) {
                m_lastProblem = "no command for event \"" + name + "\"";
                System.out.println("Auto: " + m_lastProblem);
            } else {
                commands.add(command);
            }
        }
        m_pending.clear();
        return commands;
    }

    /** Start each queued event's command as a child of the root (one that cannot start is reported). */
    private void dispatch(Coroutine root) {
        for (Command command : take()) {
            var result = root.fork(command);
            if (!result.successful()) {
                m_lastProblem = "event \"" + command.name() + "\" did not start: " + result.getFailedCommands();
                System.out.println("Auto: " + m_lastProblem);
            }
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
        }, holds).whenCanceled(m_pending::clear).named(name);
    }
}
