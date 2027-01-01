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

import org.wpilib.driverstation.RobotState;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.MathUtil;
import org.wpilib.simulation.DCMotorSim;

import first.robot.Constants.ModuleConstants;

/**
 * Simulation implementation of {@link SwerveModuleIO}, built on WPILib
 * DCMotorSim
 * physics. The real-robot version is {@link SwerveModuleIOSpark}.
 *
 * <p>
 * The SPARKs run their PID loops on the motor controller. The sim has no
 * SPARK, so this class runs its own WPILib PIDControllers inside
 * {@link #updateStates}.
 *
 * <h2>Units</h2>
 * <ul>
 * <li>{@link SwerveModuleIO} methods use meters, m/s, and radians.</li>
 * <li>DCMotorSim works at the OUTPUT side of the gearbox. It already includes
 * the gear reduction, so getAngularPosition() and getAngularVelocity() return
 * WHEEL radians and rad/s for drive, and MODULE radians and rad/s for turn.
 * They are NOT motor rotations or RPM.</li>
 * <li>This class only converts wheel radians to meters, using the wheel
 * radius.</li>
 * </ul>
 * Do NOT use the ModuleConstants encoder factors here
 * (kDrivingEncoderPositionFactor, kDrivingEncoderVelocityFactor,
 * kTurningEncoderPositionFactor). They convert SPARK native units and are only
 * correct in SwerveModuleIOSpark.
 */
public class SwerveModuleIOSim implements SwerveModuleIO {
    // Wheel radius in meters. Converts wheel radians <-> meters:
    // meters = wheelRadians * WHEEL_RADIUS_METERS
    // m/s = wheelRadPerSec * WHEEL_RADIUS_METERS
    private static final double WHEEL_RADIUS_METERS = ModuleConstants.kWheelDiameterMeters / 2.0;

    // Sim timestep in seconds. Matches the TimedRobot default loop period
    // (20 ms). If the robot loop period changes, change this too.
    private static final double LOOP_PERIOD_SECONDS = 0.02;

    // Battery voltage limit for the simulated motors, in volts.
    private static final double MAX_VOLTS = 12.0;

    private final DCMotorSim driveSim;
    private final DCMotorSim turnSim;
    private final SwerveModuleConfig config;

    // Drive velocity PID. Setpoint and measurement: wheel rad/s. Output: volts.
    // driveSimP is in volts per (wheel rad/s) of error.
    private final PIDController driveController = new PIDController(driveSimP, 0, driveSimD);
    // Turn position PID. Setpoint and measurement: module radians. Output: volts.
    // turnSimP is in volts per radian of error.
    private final PIDController turnController = new PIDController(turnSimP, 0, turnSimD);

    // Drive feedforward in volts: kS (V) * sign + kV (V per wheel rad/s) * wheel
    // rad/s
    private double driveFFVolts = 0.0;
    private double driveAppliedVolts = 0.0;
    private double turnAppliedVolts = 0.0;

    public SwerveModuleIOSim(SwerveModuleConfig config) {
        this.config = config;

        // Drive: NEO Vortex. Arguments: motor, moment of inertia (kg*m^2), gear
        // reduction (motor turns per wheel turn, > 1 means slower output).
        DCMotor driveGearbox = DCMotor.getNeoVortex(1);
        driveSim = new DCMotorSim(
                Models.singleJointedArmFromPhysicalConstants(
                        driveGearbox, driveMomentOfInertia, driveMotorReduction),
                driveGearbox);

        // Turn: NEO 550. Same arguments: motor, kg*m^2, gear reduction.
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
    public void updateStates(SwerveModuleIOStates states) {

        if (RobotState.isDisabled()) {
            // Real motor controllers output nothing when disabled; match that.
            driveAppliedVolts = 0.0;
            turnAppliedVolts = 0.0;
            driveController.reset();
            turnController.reset();
        } else {
            // 1. Run the PID loops (the SPARKs would do this on the real robot).
            // Drive - measurement: driveSim.getAngularVelocity() -> wheel rad/s,
            // setpoint: wheel rad/s, result: volts
            driveAppliedVolts = driveFFVolts + driveController.calculate(driveSim.getAngularVelocity());
            // Turn - measurement: turnSim.getAngularPosition() -> module radians,
            // setpoint: module radians, result: volts
            turnAppliedVolts = turnController.calculate(turnSim.getAngularPosition());
        }

        // 2. Step the physics. setInputVoltage expects volts; update expects seconds.
        driveAppliedVolts = Math.clamp(driveAppliedVolts, -MAX_VOLTS, MAX_VOLTS);
        turnAppliedVolts = Math.clamp(turnAppliedVolts, -MAX_VOLTS, MAX_VOLTS);
        driveSim.setInputVoltage(driveAppliedVolts);
        turnSim.setInputVoltage(turnAppliedVolts);
        driveSim.update(LOOP_PERIOD_SECONDS);
        turnSim.update(LOOP_PERIOD_SECONDS);

        // 3. Report the new readings in SwerveModuleIO units.
        states.drivePositionMeters = getDriveEncoderPosition();
        states.driveVelocityMetersPerSec = getDriveEncoderSpeedMPS();
        states.driveAppliedVolts = driveAppliedVolts;
        states.driveCurrentAmps = Math.abs(driveSim.getCurrentDraw()); // amps

        states.turnAngleRad = getTurnEncoderPosition();
        states.turnAppliedVolts = turnAppliedVolts;
        states.turnCurrentAmps = Math.abs(turnSim.getCurrentDraw()); // amps
    }

    @Override
    public double getDriveEncoderPosition() {
        // wheel radians * meters = meters (arc length = angle * radius)
        return driveSim.getAngularPosition() * WHEEL_RADIUS_METERS;
    }

    @Override
    public double getDriveEncoderSpeedMPS() {
        // wheel rad/s * meters = m/s
        return driveSim.getAngularVelocity() * WHEEL_RADIUS_METERS;
    }

    @Override
    public double getTurnEncoderPosition() {
        // turnSim.getAngularPosition() is already module radians, so no conversion
        // factor. (SwerveModuleIOSpark multiplies by 2*pi because the SPARK absolute
        // encoder reports rotations.) angleModulus wraps to -pi..pi radians.
        return MathUtil.angleModulus(turnSim.getAngularPosition());
    }

    @Override
    public void setDriveEncoderPosition(double positionMeters) {
        // meters / meters = wheel radians. setState expects (radians, rad/s).
        driveSim.setState(positionMeters / WHEEL_RADIUS_METERS, driveSim.getAngularVelocity());
    }

    @Override
    public void setDesiredDriveSpeedMPS(double speedMetersPerSec) {
        // m/s / meters = wheel rad/s. This matches the PID measurement,
        // driveSim.getAngularVelocity() (wheel rad/s).
        // (The real SPARK closed loop uses motor RPM instead; that is why
        // SwerveModuleIOSpark divides by kDrivingEncoderVelocityFactor. Don't do that
        // here.)
        double wheelRadPerSec = speedMetersPerSec / WHEEL_RADIUS_METERS;
        driveController.setSetpoint(wheelRadPerSec);

        // Feedforward in volts. driveSimKs is volts; driveSimKv is volts per
        // (wheel rad/s).
        driveFFVolts = driveSimKs * Math.signum(wheelRadPerSec) + driveSimKv * wheelRadPerSec;
    }

    @Override
    public void setDesiredTurnAngle(double angleRad) {
        // Radians. Matches the PID measurement, turnSim.getAngularPosition() (module
        // radians), and the continuous input range (-pi to pi).
        turnController.setSetpoint(angleRad);
    }

    @Override
    public double getChassisAngularOffset() {
        return config.chassisAngularOffset(); // radians
    }
}
