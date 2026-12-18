// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;

import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.units.measure.Distance;

import first.robot.Util.Constants.DrivetrainConstants;
import first.robot.generated.TunerConstants;
import first.robot.subsystems.CommandSwerveDrivetrain;

public class RobotContainer {
    
    private final CommandGamepad joystick = new CommandGamepad(0);

    public static final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        configureDefaultBindings();
        configureButtonBindings();

        drivetrain.registerTelemetry(CommandSwerveDrivetrain.logger::telemeterize);

        joystick.faceDown().onTrue(drivetrain.autoAlign(Fields.FRC_2026_REBUILT_ANDY_MARK.loadField().getTagPose(28).get().toPose2d().plus(new Transform2d(Meters.of(1), Inches.zero(), DrivetrainConstants.BLUE_ALLIANCE_FORWARD_DIRECTION))));
    }

    public void configureDefaultBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drivetrain.drive.withVelocityX(joystick.getLeftY() * DrivetrainConstants.MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(joystick.getLeftX() * DrivetrainConstants.MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-joystick.getRightX() * DrivetrainConstants.MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        // final var idle = new SwerveRequest.Idle();
        // RobotState.disabled().whileTrue(
        //     drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        // );
    }
    
    public void configureButtonBindings() {
        joystick.rightTrigger().whileTrue(drivetrain.m_vision.getPoseFromTag(28, drivetrain));
        joystick.faceUp().onTrue(Command.noRequirements(coroutine -> {drivetrain.resetPose(new Pose2d(drivetrain.getPose().getTranslation(), CommandSwerveDrivetrain.isRedAlliance() ? DrivetrainConstants.RED_ALLIANCE_FORWARD_DIRECTION : DrivetrainConstants.BLUE_ALLIANCE_FORWARD_DIRECTION));}).named("reset gyro"));
        // Run SysId routines when holding back (view)/start (menu) and X/Y.
        // Note that each routine should be run exactly once in a single log.
        // joystick.view().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.FORWARD));
        // joystick.view().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.REVERSE));
        // joystick.menu().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.FORWARD));
        // joystick.menu().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.REVERSE));

        // Reset the field-centric heading on left bumper press.
        // joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));
    }

}
