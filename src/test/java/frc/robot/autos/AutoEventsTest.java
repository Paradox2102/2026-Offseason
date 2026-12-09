package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

import frc.robot.lib.commands.Cmds;
import frc.robot.lib.commands.SimEnable;

/**
 * Path events: queued by the path, started by the auto's root, still running after the path
 * that queued them ends, and ended with the root. Uses the default scheduler (the root forks on
 * the scheduler it runs on).
 */
class AutoEventsTest {
    /** Alpha 8: the scheduler runs mechanism commands only while enabled. */
    @BeforeEach
    void enable() {
        SimEnable.set(true);
    }

    @AfterEach
    void disable() {
        SimEnable.set(false);
    }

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

    /** An event holds a mechanism; the routine's step through viaRoot takes it. */
    private record Race(Scheduler scheduler, Command root, Command event, Command step) {}

    private static Race race(AutoEvents events, boolean viaRoot) {
        var scheduler = Scheduler.getDefault();
        scheduler.cancelAll();
        var mech = new Mechanism() {};
        Command event = Cmds.loop("Prepare", () -> {}, mech);
        events.register("prepare", event);
        Command step = Cmds.loop("Shoot", () -> {}, mech);
        Command routine = Command.noRequirements(coroutine -> {
            events.begin().enqueue("prepare");
            coroutine.wait(org.wpilib.units.Units.Seconds.of(0.0));
            coroutine.yield();
            coroutine.yield();
            coroutine.await(viaRoot ? events.viaRoot(step) : step);
        }).named("Routine");
        Command root = events.root("Auto", routine);
        scheduler.schedule(root);
        for (int i = 0; i < 10; i++) {
            scheduler.run();
        }
        return new Race(scheduler, root, event, step);
    }

    @Test
    void aStepThroughTheRootEndsOnlyTheEvent() {
        var r = race(new AutoEvents(), true);
        assertTrue(r.scheduler().isRunning(r.root()), "the auto keeps running");
        assertTrue(r.scheduler().isRunning(r.step()), "the step has the mechanism");
        assertFalse(r.scheduler().isScheduledOrRunning(r.event()), "the event was interrupted");
        r.scheduler().cancel(r.root());
        r.scheduler().run();
        assertFalse(r.scheduler().isScheduledOrRunning(r.step()), "the step ends with the auto");
    }

    /** Why viaRoot exists: Commands v3 alpha-7 ends the whole auto for a step deep in the routine. */
    @Test
    void aDirectStepEndsTheWholeAuto() {
        var r = race(new AutoEvents(), false);
        assertFalse(r.scheduler().isScheduledOrRunning(r.root()));
    }
}
