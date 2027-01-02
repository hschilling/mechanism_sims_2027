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

        // SubsystemFactory figures out which robot this is and builds the right subsystems.
        SubsystemFactory subsystemFactory = new SubsystemFactory();
        flywheel = subsystemFactory.buildFlywheel();
        elevator = subsystemFactory.buildElevator();
        arm = subsystemFactory.buildArm();
        drive = subsystemFactory.buildDrive();

        // Configure the trigger bindings
        configureBindings();

        defaultCommands();
    }

    /** Use this method to define your trigger->command mappings. */
    private void configureBindings() {
        // drive

        // Menu button (called Start on older controllers): make the direction the robot faces
        // right now "forward" for field-relative driving. No requirement, so it does not
        // interrupt the drive command.
        driverController.menu().onTrue(Commands.runOnce(drive::zeroHeading));
        // Hold X: lock the wheels in an X. Requires the drive, so it pauses joystick driving.
        driverController.x().whileTrue(drive.run(drive::setX));

        // flywheel
        driverController.b().whileTrue(flywheel.runVelocityCommand(3500.0));

        // elevator
        driverController.y().onTrue(elevator.goToHeightCommand(1.0));

        // arm: 30 deg, close to horizontal, where gravity pulls hardest
        driverController.a().onTrue(arm.goToAngleCommand(Units.degreesToRadians(30.0)));
    }

    private void defaultCommands() {
        // The left stick drives (forward/back and sideways). The right stick's X axis turns.
        // Stick values are negated because pushing a stick forward or left reads negative.
        drive.setDefaultCommand(
                drive.joystickDriveCommand(
                        () ->
                                -MathUtil.applyDeadband(
                                        driverController.getLeftY(),
                                        OperatorConstants.DRIVE_DEADBAND),
                        () ->
                                -MathUtil.applyDeadband(
                                        driverController.getLeftX(),
                                        OperatorConstants.DRIVE_DEADBAND),
                        () ->
                                -MathUtil.applyDeadband(
                                        driverController.getRightX(),
                                        OperatorConstants.DRIVE_DEADBAND)));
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
