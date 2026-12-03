package frc.robot.autos;

import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.telemetry.TelemetryTable;

import bline.following.DriveType;
import bline.following.FollowerSession;
import bline.path.Path;
import frc.robot.subsystems.drive.Drive;

/**
 * Follow one BLine path, as a Commands v3 command. BLine ships only a Commands v2 command
 * (FollowPathV2); its {@link FollowerSession} does the work and knows no command framework, so this
 * class runs a session inside a v3 coroutine, the same way FollowPathV2 runs it.
 *
 * <p>The controllers are made fresh for each path: BLine changes them (continuous input,
 * tolerance, reset), so they must not be shared.
 */
public final class FollowPath {
    private final Drive m_drive;
    private final Supplier<Pose2d> m_pose;
    private final Consumer<Pose2d> m_resetPose;
    private final Supplier<ChassisVelocities> m_velocity;
    private final Consumer<ChassisVelocities> m_output;
    private final Supplier<PIDController[]> m_controllers;
    private final BooleanSupplier m_shouldFlip;
    private final TelemetryTable m_telemetry;
    private final AutoEvents m_events;

    /**
     * @param controllers new translation, rotation and cross-track controllers, in that order
     */
    public FollowPath(Drive drive, Supplier<Pose2d> pose, Consumer<Pose2d> resetPose, Supplier<ChassisVelocities> velocity,
                      Consumer<ChassisVelocities> output, Supplier<PIDController[]> controllers, BooleanSupplier shouldFlip,
                      TelemetryTable telemetry, AutoEvents events) {
        m_drive = drive;
        m_pose = pose;
        m_resetPose = resetPose;
        m_velocity = velocity;
        m_output = output;
        m_controllers = controllers;
        m_shouldFlip = shouldFlip;
        m_telemetry = telemetry;
        m_events = events;
    }

    /** Follow {@code path}. {@code resetPose}: start by setting the pose to the path's first point. */
    public Command follow(String name, Path path, boolean resetPose) {
        FollowerSession[] session = {null};
        return Command.requiring(m_drive).executing(coroutine -> {
            var pid = m_controllers.get();
            var config = new FollowerSession.Config(DriveType.SWERVE, m_pose, m_resetPose, m_velocity, m_output,
                pid[0], pid[1], pid[2]);
            session[0] = new FollowerSession(path, config, m_shouldFlip, m_events::begin).withTelemetry(m_telemetry);
            if (resetPose) {
                session[0].withPoseReset();
            }
            session[0].initialize();
            while (true) {
                session[0].execute();
                if (session[0].isFinished()) {
                    break;
                }
                coroutine.yield();
            }
            session[0].end(false);
            session[0] = null;
        }).whenCanceled(() -> {
            if (session[0] != null) {
                session[0].end(true);
                session[0] = null;
            }
        }).named("Follow " + name);
    }
}
