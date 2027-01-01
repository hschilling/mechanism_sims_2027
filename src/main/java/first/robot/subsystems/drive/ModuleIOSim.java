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
import static first.robot.subsystems.drive.DriveConstants.driveSimKs;
import static first.robot.subsystems.drive.DriveConstants.driveSimKv;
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

/**
 * Physics sim implementation of module IO.
 *
 * <p>
 * UNITS: everything in this class is in SI units at the OUTPUT side of the
 * gearbox (the wheel for drive, the module azimuth for turn):
 * <ul>
 * <li>drive position: wheel radians, drive velocity: wheel rad/s</li>
 * <li>turn position: module radians, turn velocity: module rad/s</li>
 * <li>linear distance/speed: meters, m/s</li>
 * </ul>
 * DCMotorSim already includes the gear reduction, so getAngularPosition() and
 * getAngularVelocity() return output-shaft radians and rad/s (NOT motor
 * rotations or RPM).
 *
 * <p>
 * Do NOT use the ModuleConstants encoder factors here
 * (kDrivingEncoderPositionFactor, kDrivingEncoderVelocityFactor,
 * kTurningEncoderPositionFactor). Those convert SPARK native units (motor
 * rotations, motor RPM, absolute-encoder rotations) and are only correct in
 * ModuleIOSpark.
 */
public class ModuleIOSim implements ModuleIO {
    // Wheel radius in meters. Converts wheel radians <-> meters:
    // meters = wheelRadians * WHEEL_RADIUS_METERS
    // m/s = wheelRadPerSec * WHEEL_RADIUS_METERS
    private static final double WHEEL_RADIUS_METERS = ModuleConstants.kWheelDiameterMeters / 2.0;

    private final DCMotorSim driveSim;
    private final DCMotorSim turnSim;

    private boolean driveClosedLoop = false;
    private boolean turnClosedLoop = false;
    // Drive velocity PID. Setpoint and measurement: wheel rad/s. Output: volts.
    // driveSimP is in volts per (wheel rad/s) of error.
    private PIDController driveController = new PIDController(driveSimP, 0, driveSimD);
    // Turn position PID. Setpoint and measurement: module radians. Output: volts.
    // turnSimP is in volts per radian of error.
    private PIDController turnController = new PIDController(turnSimP, 0, turnSimD);
    // Drive feedforward in volts: kS (V) * sign + kV (V per wheel rad/s) * wheel
    // rad/s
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

        // Enable wrapping for turn PID. The range is in RADIANS (-pi to pi), which
        // matches the turn setpoint and measurement units. The controller takes the
        // shortest way around, so an unwrapped measurement (e.g. 7 rad) is fine.
        turnController.enableContinuousInput(-Math.PI, Math.PI);
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        // Run closed-loop control
        if (driveClosedLoop) {
            // measurement: driveSim.getAngularVelocity() -> wheel rad/s
            // setpoint (set in setDesiredVelocity): wheel rad/s
            // result: volts
            driveAppliedVolts = driveFFVolts + driveController.calculate(driveSim.getAngularVelocity());
        } else {
            driveController.reset();
        }
        if (turnClosedLoop) {
            // measurement: turnSim.getAngularPosition() -> module radians
            // setpoint (set in setDesiredVelocity): module radians
            // result: volts
            turnAppliedVolts = turnController.calculate(turnSim.getAngularPosition());
        } else {
            turnController.reset();
        }

        // Update simulation state. setInputVoltage expects volts; update expects
        // seconds.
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
     * Returns the turning angle in radians, without the chassis offset.
     *
     * <p>
     * turnSim.getAngularPosition() is already module radians, so no conversion
     * factor is needed. (ModuleIOSpark multiplies by
     * kTurningEncoderPositionFactor = 2*pi because the SPARK absolute encoder
     * reports rotations. The sim does not.)
     */
    private double getTurningAngle() {
        return turnSim.getAngularPosition(); // module radians (not wrapped)
    }

    /**
     * Returns the current velocity of the module.
     *
     * @return velocity in m/s, angle relative to the chassis
     */
    public SwerveModuleVelocity getVelocity() {
        // wheel rad/s * meters = m/s
        double velocityMetersPerSec = driveSim.getAngularVelocity() * WHEEL_RADIUS_METERS;
        // Apply chassis angular offset to the module angle to get the angle
        // relative to the chassis. Rotation2d.fromRadians expects radians.
        return new SwerveModuleVelocity(
                velocityMetersPerSec,
                Rotation2d.fromRadians(getTurningAngle() - config.chassisAngularOffset()));
    }

    /**
     * Returns the current position of the module.
     *
     * @return distance in meters, angle relative to the chassis
     */
    public SwerveModulePosition getPosition() {
        // wheel radians * meters = meters (arc length = angle * radius)
        double distanceMeters = driveSim.getAngularPosition() * WHEEL_RADIUS_METERS;
        // Apply chassis angular offset to the module angle to get the angle
        // relative to the chassis. Rotation2d.fromRadians expects radians.
        return new SwerveModulePosition(
                distanceMeters,
                Rotation2d.fromRadians(getTurningAngle() - config.chassisAngularOffset()));
    }

    /**
     * Sets the desired velocity for the module.
     *
     * @param desiredVelocity Desired velocity (m/s) and angle (chassis-relative).
     */
    public void setDesiredVelocity(SwerveModuleVelocity desiredVelocity) {

        driveClosedLoop = true;
        turnClosedLoop = true;
        // Apply chassis angular offset to the desired velocity.
        // desiredVelocity.velocity is m/s; chassisAngularOffset() is radians.
        SwerveModuleVelocity correctedDesiredVelocity = new SwerveModuleVelocity(
                desiredVelocity.velocity,
                desiredVelocity.angle.plus(Rotation2d.fromRadians(config.chassisAngularOffset())));

        // Current module angle. Rotation2d.fromRadians expects radians.
        Rotation2d encoderRotation = Rotation2d.fromRadians(getTurningAngle());

        // Optimize the desired velocity to avoid spinning further than 90 degrees, then
        // scale velocity
        // by cosine of angle error. This scales down movement perpendicular to the
        // desired direction of
        // travel that can occur when modules change directions. This results in
        // smoother driving.
        SwerveModuleVelocity velocity = correctedDesiredVelocity.optimize(encoderRotation).cosineScale(encoderRotation);

        // Drive setpoint: convert m/s to wheel rad/s (m/s / meters = rad/s).
        // This matches the PID measurement, driveSim.getAngularVelocity() (wheel
        // rad/s).
        // (The real SPARK closed loop uses motor RPM instead; that is why
        // ModuleIOSpark divides by kDrivingEncoderVelocityFactor. Don't do that here.)
        double wheelRadPerSec = velocity.velocity / WHEEL_RADIUS_METERS;
        driveController.setSetpoint(wheelRadPerSec);

        // Feedforward in volts. driveSimKs is volts; driveSimKv is volts per
        // (wheel rad/s).
        driveFFVolts = driveSimKs * Math.signum(wheelRadPerSec) + driveSimKv * wheelRadPerSec;

        // Turn setpoint: radians (Rotation2d.getRadians() returns -pi to pi).
        // This matches the PID measurement, turnSim.getAngularPosition() (module
        // radians), and the continuous input range (-pi to pi).
        turnController.setSetpoint(velocity.angle.getRadians());

        m_desiredVelocity = desiredVelocity;
    }

    /** Zeroes all the SwerveModule encoders. */
    public void resetEncoders() {
        driveSim.setAngle(0);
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
