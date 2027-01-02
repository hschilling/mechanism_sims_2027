// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.robot.Constants.OperatorConstants;
import first.robot.subsystems.arm.Arm;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.flywheel.Flywheel;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.RunCommand;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
    // The robot's subsystems and commands are defined here...

    private final Flywheel flywheel;
    private final Elevator elevator;
    private final Arm arm;
    private final Drive drive;

    private final CommandXboxController driverController =
            new CommandXboxController(OperatorConstants.DRIVER_CONTROLLER_PORT);

    /** The container for the robot. Contains subsystems, OI devices, and commands. */
    public RobotContainer() {

        // BuildSubsystem figures out which robot this is and builds the right
        // subsystems.
        SubsystemFactory buildSubsystem = new SubsystemFactory();
        flywheel = buildSubsystem.buildFlywheel();

        elevator = buildSubsystem.buildElevator();
        arm = buildSubsystem.buildArm();
        drive = buildSubsystem.buildDrive();

        // Configure the trigger bindings
        configureBindings();

        defaultCommands();
    }

    /** Use this method to define your trigger->command mappings. */
    private void configureBindings() {
        // drive

        // Start button: make the direction the robot faces right now "forward" for field-relative
        // driving. No requirement, so it does not interrupt the drive command.
        driverController.menu().onTrue(Commands.runOnce(drive::zeroHeading));
        driverController.x().onTrue(Commands.runOnce(drive::setX));

        // flywheel
        driverController.b().whileTrue(flywheel.runVelocityCommand(3500.0));

        // elevator
        driverController.y().onTrue(elevator.goToHeightCommand(1.0));

        // arm
        driverController
                .a()
                .onTrue(
                        arm.goToAngleCommand(
                                Units.degreesToRadians(30.0))); // 30 deg (heavy gravity!)
    }

    private void defaultCommands() {
        drive.setDefaultCommand(
                // The left stick controls translation of the robot.
                // Turning is controlled by the X axis of the right stick.
                new RunCommand(
                        () ->
                                drive.drive(
                                        -MathUtil.applyDeadband(
                                                driverController.getLeftY(),
                                                OperatorConstants.DRIVE_DEADBAND),
                                        -MathUtil.applyDeadband(
                                                driverController.getLeftX(),
                                                OperatorConstants.DRIVE_DEADBAND),
                                        -MathUtil.applyDeadband(
                                                driverController.getRightX(),
                                                OperatorConstants.DRIVE_DEADBAND),
                                        true),
                        drive));
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        // An example command will be run in autonomous
        return Commands.none();
    }
}
