// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package first.robot.subsystems.drive;

import static first.robot.subsystems.drive.DriveConstants.driveMomentOfInertia;
import static first.robot.subsystems.drive.DriveConstants.driveMotorReduction;
import static first.robot.subsystems.drive.DriveConstants.driveSimD;
import static first.robot.subsystems.drive.DriveConstants.driveSimP;
import static first.robot.subsystems.drive.DriveConstants.turnMomentOfInertia;
import static first.robot.subsystems.drive.DriveConstants.turnMotorReduction;
import static first.robot.subsystems.drive.DriveConstants.turnSimD;
import static first.robot.subsystems.drive.DriveConstants.turnSimP;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
// import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

import first.robot.Constants.ModuleConstants;

/** Physics sim implementation of module IO. */
public class ModuleIOSim implements ModuleIO {
    private final DCMotorSim driveSim;
    private final DCMotorSim turnSim;

    private boolean driveClosedLoop = false;
    private boolean turnClosedLoop = false;
    private PIDController driveController = new PIDController(driveSimP, 0, driveSimD);
    private PIDController turnController = new PIDController(turnSimP, 0, turnSimD);
    private double driveFFVolts = 0.0;
    private double driveAppliedVolts = 0.0;
    private double turnAppliedVolts = 0.0;
    private ModuleConfig config;
    private SwerveModuleVelocity m_desiredVelocity = new SwerveModuleVelocity(0.0, new Rotation2d());

    public ModuleIOSim(ModuleConfig config) {
        this.config = config;
        // Create drive and turn sim models
        DCMotor driveGearbox = DCMotor.getNeoVortex(1);
        driveSim = new DCMotorSim(
                Models.singleJointedArmFromPhysicalConstants(
                        driveGearbox, driveMomentOfInertia, driveMotorReduction),
                driveGearbox);

        // Create turn motor simulation
        // NEO 550 motor with gear reduction and moment of inertia
        DCMotor turnGearbox = DCMotor.getNeo550(1);
        turnSim = new DCMotorSim(
                Models.singleJointedArmFromPhysicalConstants(
                        turnGearbox, turnMomentOfInertia, turnMotorReduction),
                turnGearbox);

        // Enable wrapping for turn PID
        turnController.enableContinuousInput(-Math.PI, Math.PI);
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        // Run closed-loop control
        if (driveClosedLoop) {
            driveAppliedVolts = driveFFVolts + driveController.calculate(driveSim.getAngularVelocity());
        } else {
            driveController.reset();
        }
        if (turnClosedLoop) {
            turnAppliedVolts = turnController.calculate(turnSim.getAngularPosition());
        } else {
            turnController.reset();
        }

        // Update simulation state
        driveSim.setInputVoltage(Math.clamp(driveAppliedVolts, -12.0, 12.0));
        turnSim.setInputVoltage(Math.clamp(turnAppliedVolts, -12.0, 12.0));
        driveSim.update(0.02);
        turnSim.update(0.02);

        // Update drive inputs
        inputs.driveConnected = true;
        inputs.drivePositionRad = driveSim.getAngularPosition();
        inputs.driveVelocityRadPerSec = driveSim.getAngularVelocity();
        inputs.driveAppliedVolts = driveAppliedVolts;
        inputs.driveCurrentAmps = Math.abs(driveSim.getCurrentDraw());

        // Update turn inputs
        inputs.turnConnected = true;
        inputs.turnPosition = new Rotation2d(turnSim.getAngularPosition());
        inputs.turnVelocityRadPerSec = turnSim.getAngularVelocity();
        inputs.turnAppliedVolts = turnAppliedVolts;
        inputs.turnCurrentAmps = Math.abs(turnSim.getCurrentDraw());

        // // Update odometry inputs (50Hz because high-frequency odometry in sim
        // doesn't
        // // matter)
        // inputs.odometryTimestamps = new double[] { Timer.getMonotonicTimestamp() };
        // inputs.odometryDrivePositionsRad = new double[] { inputs.drivePositionRad };
        // inputs.odometryTurnPositions = new Rotation2d[] { inputs.turnPosition };
    }

    /* From REV template */
    /**
     * Returns the turning encoder angle in radians, without the chassis offset.
     */
    private double getTurningAngle() {
        Rotation2d turnPosition = new Rotation2d(turnSim.getAngularPosition());
        // return m_turningEncoder.getPosition().get() *
        // ModuleConstants.kTurningEncoderPositionFactor;
        return turnPosition.getRadians() * ModuleConstants.kTurningEncoderPositionFactor;
    }

  /**
   * Returns the current velocity of the module.
   *
   * @return The current velocity of the module.
   */
  public SwerveModuleVelocity getVelocity() {
    // Apply chassis angular offset to the encoder position to get the position
    // relative to the chassis.
    return new SwerveModuleVelocity(
        driveSim.getAngularVelocity() * ModuleConstants.kDrivingEncoderVelocityFactor,
        Rotation2d.fromRadians(getTurningAngle() - config.chassisAngularOffset()));
  }

    /**
     * Returns the current position of the module.
     *
     * @return The current position of the module.
     */
    public SwerveModulePosition getPosition() {
        // Apply chassis angular offset to the encoder position to get the position
        // relative to the chassis.
        return new SwerveModulePosition(
                driveSim.getAngularPosition() * ModuleConstants.kDrivingEncoderPositionFactor,
                Rotation2d.fromRadians(getTurningAngle() - config.chassisAngularOffset()));
    }

    /**
     * Sets the desired velocity for the module.
     *
     * @param desiredVelocity Desired velocity with velocity and angle.
     */
    public void setDesiredVelocity(SwerveModuleVelocity desiredVelocity) {
        // Apply chassis angular offset to the desired velocity.
        SwerveModuleVelocity correctedDesiredVelocity = new SwerveModuleVelocity(
                desiredVelocity.velocity,
                desiredVelocity.angle.plus(Rotation2d.fromRadians(config.chassisAngularOffset())));

        Rotation2d encoderRotation = Rotation2d.fromRadians(getTurningAngle());

        // Optimize the desired velocity to avoid spinning further than 90 degrees, then
        // scale velocity
        // by cosine of angle error. This scales down movement perpendicular to the
        // desired direction of
        // travel that can occur when modules change directions. This results in
        // smoother driving.
        SwerveModuleVelocity velocity = correctedDesiredVelocity.optimize(encoderRotation).cosineScale(encoderRotation);

        // Command driving and turning SPARKS towards their respective setpoints. The
        // SPARK closed
        // loop runs in native units (RPM and rotations).
        driveController.setSetpoint(
                velocity.velocity / ModuleConstants.kDrivingEncoderVelocityFactor);
        turnController.setSetpoint(
                velocity.angle.getRadians() / ModuleConstants.kTurningEncoderPositionFactor);

        m_desiredVelocity = desiredVelocity;
    }

    /** Zeroes all the SwerveModule encoders. */
    public void resetEncoders() {
        turnSim.setAngle(0);
    }

    public void periodic() {
        Telemetry.log("Swerve/TurnVoltage/" + Integer.toString(config.turnCanId()), turnSim.getInputVoltage());
    }

    /* from 6328 */

    // @Override
    // public void setDriveOpenLoop(double output) {
    // driveClosedLoop = false;
    // driveAppliedVolts = output;
    // }

    // @Override
    // public void setTurnOpenLoop(double output) {
    // turnClosedLoop = false;
    // turnAppliedVolts = output;
    // }

    // @Override
    // public void setDriveVelocity(double velocityRadPerSec) {
    // driveClosedLoop = true;
    // driveFFVolts = driveSimKs * Math.signum(velocityRadPerSec) + driveSimKv *
    // velocityRadPerSec;
    // driveController.setSetpoint(velocityRadPerSec);
    // }

    // @Override
    // public void setTurnPosition(Rotation2d rotation) {
    // turnClosedLoop = true;
    // turnController.setSetpoint(rotation.getRadians());
    // }
}
