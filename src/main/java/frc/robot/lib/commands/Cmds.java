package frc.robot.lib.commands;

import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.NeedsNameBuilderStage;
import org.wpilib.command3.Scheduler;

/**
 * Small Commands v3 helpers for the patterns this robot used in Commands v2.
 *
 * <p>A v3 command is one function (its "body") that runs as a coroutine: it does some work, calls
 * {@code coroutine.yield()} to wait for the next loop, and ends when the function returns. Code
 * before the loop is v2's initialize(), the loop is execute(), and code after it is end(). A
 * command that is canceled stops at its yield and never reaches the code after the loop, so
 * cleanup that must always happen goes in {@code whenCanceled} too.
 */
public final class Cmds {
    private Cmds() {}

    /** A command that holds these mechanisms (or none) and runs {@code body}. */
    public static NeedsNameBuilderStage body(Consumer<Coroutine> body, Mechanism... requirements) {
        return requirements.length == 0
            ? Command.noRequirements(body)
            : Command.requiring(Arrays.asList(requirements)).executing(body);
    }

    /** v2 runOnce: run {@code action} once and end. */
    public static Command once(String name, Runnable action, Mechanism... requirements) {
        return body(coroutine -> action.run(), requirements).named(name);
    }

    /** v2 run: run {@code action} every loop until canceled. */
    public static Command loop(String name, Runnable action, Mechanism... requirements) {
        return body(coroutine -> {
            while (true) {
                action.run();
                coroutine.yield();
            }
        }, requirements).named(name);
    }

    /** v2 runEnd: run {@code action} every loop until canceled, then {@code end}. */
    public static Command runEnd(String name, Runnable action, Runnable end, Mechanism... requirements) {
        return body(coroutine -> {
            while (true) {
                action.run();
                coroutine.yield();
            }
        }, requirements).whenCanceled(end).named(name);
    }

    /** v2 startEnd: run {@code start}, hold the mechanisms until canceled, then {@code end}. */
    public static Command startEnd(String name, Runnable start, Runnable end, Mechanism... requirements) {
        return body(coroutine -> {
            start.run();
            while (true) {
                coroutine.yield();
            }
        }, requirements).whenCanceled(end).named(name);
    }

    /**
     * v2 beforeStarting + finallyDo: run {@code before}, then {@code inner}, then {@code after},
     * also when canceled or interrupted. Holds the same mechanisms as {@code inner}, so it
     * interrupts what {@code inner} would.
     */
    public static Command wrap(String name, Command inner, Runnable before, Runnable after) {
        Consumer<Coroutine> body = coroutine -> {
            before.run();
            coroutine.await(inner);
            after.run();
        };
        var stage = inner.requirements().isEmpty()
            ? Command.noRequirements(body)
            : Command.requiring(inner.requirements()).executing(body);
        return stage.whenCanceled(after).named(name);
    }

    /** v2 beforeStarting: run {@code before}, then {@code inner}. */
    public static Command before(String name, Runnable before, Command inner) {
        return wrap(name, inner, before, () -> {});
    }

    /**
     * v2 defer: build the command when it starts (for a value read at that time). Holds no
     * mechanisms itself; the built command holds its own while it runs.
     */
    public static Command defer(String name, Supplier<Command> supplier) {
        return Command.noRequirements(coroutine -> coroutine.await(supplier.get())).named(name);
    }

    /** v2 either: run {@code onTrue} or {@code onFalse}, picked when it starts. */
    public static Command either(String name, Command onTrue, Command onFalse, BooleanSupplier condition) {
        return defer(name, () -> condition.getAsBoolean() ? onTrue : onFalse);
    }

    /** Wait a number of seconds read when the wait starts. */
    public static Command waitSeconds(String name, DoubleSupplier seconds) {
        return Command.noRequirements(coroutine -> coroutine.wait(Seconds.of(seconds.getAsDouble()))).named(name);
    }

    /** Wait a fixed number of seconds. */
    public static Command waitSeconds(double seconds) {
        return Command.waitFor(Seconds.of(seconds)).named("Wait " + seconds + " s");
    }

    /** Wait until {@code condition} is true. */
    public static Command waitUntil(String name, BooleanSupplier condition) {
        return Command.waitUntil(condition).named(name);
    }

    /**
     * No command drives this mechanism now (v2: {@code getCurrentCommand() == null}). In v3 a
     * mechanism always runs its default command, which is "idle" unless one is set; that counts as
     * free.
     */
    public static boolean isFree(Mechanism mechanism) {
        var defaultCommand = mechanism.getDefaultCommand();
        for (var command : mechanism.getRunningCommands()) {
            if (command != defaultCommand) {
                return false;
            }
        }
        return true;
    }

    /**
     * Cancels every queued and running command. {@link Scheduler#cancelAll()} (alpha-7) iterates
     * its running map while it calls each cancel hook, so a hook that cancels another command
     * crashes it (ConcurrentModificationException). This cancels a copy, a few passes at most.
     */
    public static void cancelAll(Scheduler scheduler) {
        for (int pass = 0; pass < 10; pass++) {
            List<Command> commands = new ArrayList<>(scheduler.getQueuedCommands());
            commands.addAll(scheduler.getRunningCommands());
            if (commands.isEmpty()) {
                return;
            }
            for (Command command : commands) {
                scheduler.cancel(command);
            }
        }
    }

    /**
     * The scheduler's turn in one robot loop. Enabled: run it. Disabled: do not run it (Robot stops
     * every command at disable), but poll its button loop. CommandGamepad buttons are Triggers on
     * that loop, and a Trigger's value changes only when the loop polls it: without this, a button
     * an opmode uses while disabled (reset heading, calibration capture) never sees a press.
     * Nothing binds commands to Triggers (OpModeBindings uses its own events), so this poll only
     * updates the button values.
     */
    public static void runLoop(Scheduler scheduler, boolean enabled) {
        if (enabled) {
            scheduler.run();
        } else {
            scheduler.getDefaultEventLoop().poll();
        }
    }

    /** A command that does nothing and ends at once. */
    public static Command none(String name) {
        return Command.noRequirements(coroutine -> {}).named(name);
    }
}
