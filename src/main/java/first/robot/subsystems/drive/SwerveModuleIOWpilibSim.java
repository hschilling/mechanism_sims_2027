// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package first.robot.subsystems.drive;

import first.robot.Constants;
import first.robot.Constants.SwerveSimConstants;
import first.robot.util.SimBattery;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.MathUtil;
import org.wpilib.simulation.DCMotorSim;

/**
 * Simulation implementation of {@link SwerveModuleIO} that uses ONLY WPILib: DCMotorSim physics and
 * WPILib PIDControllers. The real-robot version is {@link SwerveModuleIOSpark}.
 *
 * <p>This is the ALTERNATIVE sim. The recommended one is {@link SwerveModuleIOSparkSim}, which runs
 * the real SPARK code and gains in REV's SPARK simulator (same pattern as the arm, elevator, and
 * flywheel). This class does not run the real SPARK config; it uses its own sim-only gains from
 * {@code SwerveSimConstants}. Pick one with {@code SwerveSimConstants.USE_REV_SPARK_SIM}.
 *
 * <p>The SPARKs run their PID loops on the motor controller. The sim has no SPARK, so this class
 * runs its own WPILib PIDControllers inside {@link #updateStates}.
 *
 * <h2>Units</h2>
 *
 * <ul>
 *   <li>{@link SwerveModuleIO} methods use meters, m/s, and radians.
 *   <li>DCMotorSim works at the OUTPUT side of the gearbox. It already includes the gear reduction,
 *       so getAngularPosition() and getAngularVelocity() return WHEEL radians and rad/s for drive,
 *       and MODULE radians and rad/s for turn. They are NOT motor rotations or RPM.
 *   <li>This class only converts wheel radians to meters, using the wheel radius.
 * </ul>
 *
 * Do NOT use the SwerveModuleConfig encoder factors here (driveMetersPerMotorRotation,
 * driveMetersPerSecPerMotorRpm, turnRadiansPerEncoderRotation). They convert SPARK native units and
 * are only correct in SwerveModuleIOSpark.
 */
public class SwerveModuleIOWpilibSim implements SwerveModuleIO {
    // Battery voltage limit for the simulated motors, in volts.
    private static final double MAX_VOLTS = 12.0;

    private final DCMotorSim driveSim;
    private final DCMotorSim turnSim;

    // Wheel radius in meters. Converts wheel radians <-> meters:
    // meters = wheelRadians * wheelRadiusMeters
    // m/s = wheelRadPerSec * wheelRadiusMeters
    private final double wheelRadiusMeters;

    // Drive feedforward kV in volts per (wheel rad/s). Computed from the config so it stays
    // right if the pinion or motor changes. DCMotor.Kv is MOTOR rad/s per volt; dividing by the
    // reduction gives WHEEL rad/s per volt; flipping it gives volts per wheel rad/s.
    private final double driveKv;

    // Drive velocity PID. Setpoint and measurement: wheel rad/s. Output: volts.
    // DRIVE_SIM_P is in volts per (wheel rad/s) of error.
    private final PIDController driveController =
            new PIDController(SwerveSimConstants.DRIVE_SIM_P, 0, SwerveSimConstants.DRIVE_SIM_D);
    // Turn position PID. Setpoint and measurement: module radians. Output: volts.
    // TURN_SIM_P is in volts per radian of error.
    private final PIDController turnController =
            new PIDController(SwerveSimConstants.TURN_SIM_P, 0, SwerveSimConstants.TURN_SIM_D);

    // Drive feedforward in volts: kS (V) * sign + kV (V per wheel rad/s) * wheel
    // rad/s
    private double driveFFVolts = 0.0;
    private double driveAppliedVolts = 0.0;
    private double turnAppliedVolts = 0.0;

    // Only the gearing, wheel size, and motor models of the config are used (the WPILib sim
    // has no SPARKs to configure).
    public SwerveModuleIOWpilibSim(SwerveModuleConfig config) {
        wheelRadiusMeters = config.wheelDiameterMeters() / 2.0;
        // Drive motor. Arguments: motor, moment of inertia (kg*m^2), gear
        // reduction (motor turns per wheel turn, > 1 means slower output).
        // The reduction comes from the config, the same value the real
        // robot uses, so changing the pinion changes the sim too.
        DCMotor driveGearbox = config.driveMotor();
        double driveReduction = config.driveReduction();
        driveKv = driveReduction / driveGearbox.Kv;
        // Note: the 2027 Models class has no "wheel" factory. A DCMotorSim needs this two-state
        // (position + velocity) model, and the single-jointed-arm one is the right fit for a wheel
        // too.
        driveSim =
                new DCMotorSim(
                        Models.singleJointedArmFromPhysicalConstants(
                                driveGearbox,
                                SwerveSimConstants.DRIVE_MOMENT_OF_INERTIA_KG_METERS_SQ,
                                driveReduction),
                        driveGearbox);

        // Turn motor. Same arguments: motor, kg*m^2, gear reduction.
        DCMotor turnGearbox = config.turnMotor();
        turnSim =
                new DCMotorSim(
                        Models.singleJointedArmFromPhysicalConstants(
                                turnGearbox,
                                SwerveSimConstants.TURN_MOMENT_OF_INERTIA_KG_METERS_SQ,
                                SwerveSimConstants.TURN_MOTOR_REDUCTION),
                        turnGearbox);

        // Enable wrapping for turn PID. The range is in RADIANS (-pi to pi), which
        // matches the turn setpoint and measurement units. The controller takes the
        // shortest way around, so an unwrapped measurement (e.g. 7 rad) is fine.
        turnController.enableContinuousInput(-Math.PI, Math.PI);

        // Start the drive distance at 0 m.
        resetDrivePosition(0.0);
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
            driveAppliedVolts =
                    driveFFVolts + driveController.calculate(driveSim.getAngularVelocity());
            // Turn - measurement: turnSim.getAngularPosition() -> module radians,
            // setpoint: module radians, result: volts
            turnAppliedVolts = turnController.calculate(turnSim.getAngularPosition());
        }

        // 2. Step the physics. setInputVoltage expects volts; update expects seconds.
        driveAppliedVolts = Math.clamp(driveAppliedVolts, -MAX_VOLTS, MAX_VOLTS);
        turnAppliedVolts = Math.clamp(turnAppliedVolts, -MAX_VOLTS, MAX_VOLTS);
        driveSim.setInputVoltage(driveAppliedVolts);
        turnSim.setInputVoltage(turnAppliedVolts);
        driveSim.update(Constants.LOOP_PERIOD_SECONDS); // seconds, one robot loop
        turnSim.update(Constants.LOOP_PERIOD_SECONDS);

        // 3. Report the new readings in SwerveModuleIO units.
        states.drivePositionMeters = getDriveEncoderPosition();
        states.driveVelocityMetersPerSec = getDriveVelocityMetersPerSec();
        states.driveAppliedVolts = driveAppliedVolts;
        states.driveCurrentAmps = Math.abs(driveSim.getCurrentDraw()); // amps

        states.turnPositionRadians = getTurnEncoderPosition();
        states.turnAppliedVolts = turnAppliedVolts;
        states.turnCurrentAmps = Math.abs(turnSim.getCurrentDraw()); // amps

        // 4. Add both motors' battery current to the battery total.
        // Robot.simulationPeriodic() sags the battery once per loop using the sum of
        // ALL mechanisms and the drive. SimBattery turns motor current into battery
        // current with the duty cycle. This sim has no SPARK, so the duty cycle is
        // applied volts / MAX_VOLTS (this sim always assumes a 12 V supply).
        SimBattery.addMotorCurrent(states.driveCurrentAmps, driveAppliedVolts / MAX_VOLTS);
        SimBattery.addMotorCurrent(states.turnCurrentAmps, turnAppliedVolts / MAX_VOLTS);
    }

    private double getDriveEncoderPosition() {
        // wheel radians * meters = meters (arc length = angle * radius)
        return driveSim.getAngularPosition() * wheelRadiusMeters;
    }

    private double getDriveVelocityMetersPerSec() {
        // wheel rad/s * meters = m/s
        return driveSim.getAngularVelocity() * wheelRadiusMeters;
    }

    private double getTurnEncoderPosition() {
        // turnSim.getAngularPosition() is already module radians, so no conversion
        // factor. (SwerveModuleIOSpark multiplies by 2*pi because the SPARK absolute
        // encoder reports rotations.) angleModulus wraps to -pi..pi radians.
        return MathUtil.angleModulus(turnSim.getAngularPosition());
    }

    @Override
    public void resetDrivePosition(double positionMeters) {
        // meters / meters = wheel radians. setState expects (radians, rad/s).
        driveSim.setState(positionMeters / wheelRadiusMeters, driveSim.getAngularVelocity());
    }

    @Override
    public void setDriveVelocityMetersPerSec(double speedMetersPerSec) {
        // m/s / meters = wheel rad/s. This matches the PID measurement,
        // driveSim.getAngularVelocity() (wheel rad/s).
        // (The real SPARK closed loop uses motor RPM instead; that is why
        // SwerveModuleIOSpark divides by DRIVE_ENCODER_VELOCITY_FACTOR. Don't do that
        // here.)
        double wheelRadPerSec = speedMetersPerSec / wheelRadiusMeters;
        driveController.setSetpoint(wheelRadPerSec);

        // Feedforward in volts. DRIVE_SIM_KS is volts; DRIVE_SIM_KV is volts per
        // (wheel rad/s).
        driveFFVolts =
                SwerveSimConstants.DRIVE_SIM_KS * Math.signum(wheelRadPerSec)
                        + driveKv * wheelRadPerSec;
    }

    @Override
    public void setTurnPositionRadians(double angleRadians) {
        // Radians. Matches the PID measurement, turnSim.getAngularPosition() (module
        // radians), and the continuous input range (-pi to pi).
        turnController.setSetpoint(angleRadians);
    }
}
