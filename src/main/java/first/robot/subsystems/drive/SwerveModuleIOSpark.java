// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.drive;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import first.robot.Constants.ModuleConstants;

/**
 * Real-robot implementation of {@link SwerveModuleIO} for a REV MAXSwerve module: SPARK Flex + NEO
 * Vortex for drive, SPARK MAX + NEO 550 for turn, and a Through Bore absolute encoder on the turn
 * SPARK. The sim versions are {@link SwerveModuleIOSparkSim} (extends this class and runs it in
 * REV's SPARK simulator) and {@link SwerveModuleIOWpilibSim} (WPILib only).
 *
 * <h2>Units</h2>
 *
 * {@link SwerveModuleConfig} does not set SPARK conversion factors, so the SPARKs report and expect
 * NATIVE units:
 *
 * <ul>
 *   <li>drive encoder position: MOTOR rotations
 *   <li>drive encoder velocity: MOTOR RPM
 *   <li>absolute (turn) encoder position: MODULE rotations (0 to 1)
 * </ul>
 *
 * This class converts those to the {@link SwerveModuleIO} units (meters, m/s, radians) with the
 * ModuleConstants factors. This is the ONLY class where those factors belong.
 *
 * <ul>
 *   <li>DRIVING_ENCODER_POSITION_FACTOR: meters per motor rotation
 *   <li>DRIVING_ENCODER_VELOCITY_FACTOR: (m/s) per motor RPM
 *   <li>TURNING_ENCODER_POSITION_FACTOR: radians per rotation (2*pi)
 * </ul>
 */
public class SwerveModuleIOSpark implements SwerveModuleIO {
    // protected so SwerveModuleIOSparkSim can wrap these in REV's SPARK simulator
    protected final SparkFlex m_drivingSpark;
    protected final SparkMax m_turningSpark;

    private final RelativeEncoder m_drivingEncoder;
    private final AbsoluteEncoder m_turningEncoder;

    private final SparkClosedLoopController m_drivingClosedLoopController;
    private final SparkClosedLoopController m_turningClosedLoopController;

    public SwerveModuleIOSpark(SwerveModuleConfig config) {
        m_drivingSpark = new SparkFlex(config.canPort(), config.driveCanId(), MotorType.kBrushless);
        m_turningSpark = new SparkMax(config.canPort(), config.turnCanId(), MotorType.kBrushless);

        m_drivingEncoder = m_drivingSpark.getEncoder();
        m_turningEncoder = m_turningSpark.getAbsoluteEncoder();

        m_drivingClosedLoopController = m_drivingSpark.getClosedLoopController();
        m_turningClosedLoopController = m_turningSpark.getClosedLoopController();

        // Apply the respective configurations to the SPARKS. Reset parameters before
        // applying the configuration to bring the SPARK to a known good state. Persist
        // the settings to the SPARK to avoid losing them on a power cycle.
        m_drivingSpark.configure(
                config.driveConfig(),
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
        m_turningSpark.configure(
                config.turnConfig(),
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);

        // Start the drive distance at 0 m.
        resetDrivePosition(0.0);
    }

    @Override
    public void updateStates(SwerveModuleIOStates states) {
        states.drivePositionMeters = getDriveEncoderPosition();
        states.driveVelocityMetersPerSec = getDriveEncoderSpeedMPS();
        // applied output is a duty cycle (-1 to 1); times bus voltage (volts) = volts
        states.driveAppliedVolts =
                m_drivingSpark.getAppliedOutput().get() * m_drivingSpark.getBusVoltage().get();
        states.driveCurrentAmps = m_drivingSpark.getOutputCurrent().get(); // amps

        states.turnPositionRadians = getTurnEncoderPosition();
        states.turnAppliedVolts =
                m_turningSpark.getAppliedOutput().get() * m_turningSpark.getBusVoltage().get();
        states.turnCurrentAmps = m_turningSpark.getOutputCurrent().get(); // amps
    }

    private double getDriveEncoderPosition() {
        // motor rotations * (meters per motor rotation) = meters
        return m_drivingEncoder.getPosition().get()
                * ModuleConstants.DRIVING_ENCODER_POSITION_FACTOR;
    }

    private double getDriveEncoderSpeedMPS() {
        // motor RPM * ((m/s) per motor RPM) = m/s
        return m_drivingEncoder.getVelocity().get()
                * ModuleConstants.DRIVING_ENCODER_VELOCITY_FACTOR;
    }

    private double getTurnEncoderPosition() {
        // module rotations (0 to 1) * (2*pi radians per rotation) = radians (0 to 2*pi)
        return m_turningEncoder.getPosition().get()
                * ModuleConstants.TURNING_ENCODER_POSITION_FACTOR;
    }

    @Override
    public void resetDrivePosition(double positionMeters) {
        // meters / (meters per motor rotation) = motor rotations (what the SPARK
        // expects)
        m_drivingEncoder.setPosition(
                positionMeters / ModuleConstants.DRIVING_ENCODER_POSITION_FACTOR);
    }

    @Override
    public void setDriveVelocityMetersPerSec(double speedMetersPerSec) {
        // kVelocity setpoint is in the SPARK's native velocity unit: MOTOR RPM.
        // m/s / ((m/s) per motor RPM) = motor RPM
        m_drivingClosedLoopController.setSetpoint(
                speedMetersPerSec / ModuleConstants.DRIVING_ENCODER_VELOCITY_FACTOR,
                ControlType.kVelocity);
    }

    @Override
    public void setTurnPositionRadians(double angleRad) {
        // kPosition setpoint is in the absolute encoder's native unit: ROTATIONS.
        // radians / (2*pi radians per rotation) = rotations. Negative values are OK
        // because position wrapping (0 to 1) is enabled in SwerveModuleConfig.
        m_turningClosedLoopController.setSetpoint(
                angleRad / ModuleConstants.TURNING_ENCODER_POSITION_FACTOR, ControlType.kPosition);
    }
}
