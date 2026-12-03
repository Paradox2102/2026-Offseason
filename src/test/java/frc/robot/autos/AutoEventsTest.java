package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

import frc.robot.lib.commands.Cmds;

/**
 * Path events: queued by the path, started by the auto's root, still running after the path
 * that queued them ends, and ended with the root. Uses the default scheduler (the root forks on
 * the scheduler it runs on).
 */
class AutoEventsTest {
    @Test
    void anEventOutlivesItsPathAndEndsWithTheAuto() {
        var scheduler = Scheduler.getDefault();
        scheduler.cancelAll();
        var events = new AutoEvents();
        int[] eventLoops = {0};
        var eventCommand = Cmds.loop("Event", () -> eventLoops[0]++);
        events.register("intake", eventCommand);

        // A "path" that passes the event at once and ends after 3 loops.
        Command path = Command.noRequirements(coroutine -> {
            events.begin().enqueue("intake");
            for (int i = 0; i < 3; i++) {
                coroutine.yield();
            }
        }).named("Path");
        Command root = events.root("Auto", path);
        scheduler.schedule(root);
        for (int i = 0; i < 10; i++) {
            scheduler.run();
        }
        assertTrue(scheduler.isRunning(eventCommand), "the event runs after the path ended");
        assertTrue(eventLoops[0] >= 8);

        scheduler.cancel(root);
        scheduler.run();
        assertFalse(scheduler.isScheduledOrRunning(eventCommand), "the event ends with the auto");
        assertEquals(0, events.pendingCount());
    }

    @Test
    void anUnknownEventIsReportedAndSkipped() {
        var events = new AutoEvents();
        events.begin().enqueue("nothing");
        assertTrue(events.take().isEmpty());
        assertTrue(events.lastProblem().contains("nothing"));
    }
}
