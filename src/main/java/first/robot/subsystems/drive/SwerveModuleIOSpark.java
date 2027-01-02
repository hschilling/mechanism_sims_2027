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
 * SwerveModuleConfig factors. This is the ONLY class where those factors belong.
 *
 * <ul>
 *   <li>driveMetersPerMotorRotation: meters per motor rotation
 *   <li>driveMetersPerSecPerMotorRpm: (m/s) per motor RPM
 *   <li>turnRadiansPerEncoderRotation: radians per rotation (2*pi)
 * </ul>
 */
public class SwerveModuleIOSpark implements SwerveModuleIO {
    // protected so SwerveModuleIOSparkSim can wrap these in REV's SPARK simulator
    protected final SparkFlex driveSpark;
    protected final SparkMax turnSpark;

    private final RelativeEncoder driveEncoder;
    private final AbsoluteEncoder turnEncoder;

    // Unit conversion factors from the config (see SwerveModuleConfig)
    private final double driveMetersPerMotorRotation;
    private final double driveMetersPerSecPerMotorRpm;
    private final double turnRadiansPerEncoderRotation;

    private final SparkClosedLoopController driveClosedLoopController;
    private final SparkClosedLoopController turnClosedLoopController;

    public SwerveModuleIOSpark(SwerveModuleConfig config) {
        driveMetersPerMotorRotation = config.driveMetersPerMotorRotation();
        driveMetersPerSecPerMotorRpm = config.driveMetersPerSecPerMotorRpm();
        turnRadiansPerEncoderRotation = config.turnRadiansPerEncoderRotation();

        driveSpark = new SparkFlex(config.canPort(), config.driveCanId(), MotorType.kBrushless);
        turnSpark = new SparkMax(config.canPort(), config.turnCanId(), MotorType.kBrushless);

        driveEncoder = driveSpark.getEncoder();
        turnEncoder = turnSpark.getAbsoluteEncoder();

        driveClosedLoopController = driveSpark.getClosedLoopController();
        turnClosedLoopController = turnSpark.getClosedLoopController();

        // Apply the respective configurations to the SPARKS. Reset parameters before
        // applying the configuration to bring the SPARK to a known good state. Persist
        // the settings to the SPARK to avoid losing them on a power cycle.
        driveSpark.configure(
                config.driveConfig(),
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
        turnSpark.configure(
                config.turnConfig(),
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);

        // Start the drive distance at 0 m.
        resetDrivePosition(0.0);
    }

    @Override
    public void updateStates(SwerveModuleIOStates states) {
        states.drivePositionMeters = getDriveEncoderPosition();
        states.driveVelocityMetersPerSec = getDriveVelocityMetersPerSec();
        // applied output is a duty cycle (-1 to 1); times bus voltage (volts) = volts
        states.driveAppliedVolts =
                driveSpark.getAppliedOutput().get() * driveSpark.getBusVoltage().get();
        states.driveCurrentAmps = driveSpark.getOutputCurrent().get(); // amps

        states.turnPositionRadians = getTurnEncoderPosition();
        states.turnAppliedVolts =
                turnSpark.getAppliedOutput().get() * turnSpark.getBusVoltage().get();
        states.turnCurrentAmps = turnSpark.getOutputCurrent().get(); // amps
    }

    private double getDriveEncoderPosition() {
        // motor rotations * (meters per motor rotation) = meters
        return driveEncoder.getPosition().get() * driveMetersPerMotorRotation;
    }

    private double getDriveVelocityMetersPerSec() {
        // motor RPM * ((m/s) per motor RPM) = m/s
        return driveEncoder.getVelocity().get() * driveMetersPerSecPerMotorRpm;
    }

    private double getTurnEncoderPosition() {
        // module rotations (0 to 1) * (2*pi radians per rotation) = radians (0 to 2*pi)
        return turnEncoder.getPosition().get() * turnRadiansPerEncoderRotation;
    }

    @Override
    public void resetDrivePosition(double positionMeters) {
        // meters / (meters per motor rotation) = motor rotations (what the SPARK
        // expects)
        driveEncoder.setPosition(positionMeters / driveMetersPerMotorRotation);
    }

    @Override
    public void setDriveVelocityMetersPerSec(double speedMetersPerSec) {
        // kVelocity setpoint is in the SPARK's native velocity unit: MOTOR RPM.
        // m/s / ((m/s) per motor RPM) = motor RPM
        driveClosedLoopController.setSetpoint(
                speedMetersPerSec / driveMetersPerSecPerMotorRpm, ControlType.kVelocity);
    }

    @Override
    public void setTurnPositionRadians(double angleRadians) {
        // kPosition setpoint is in the absolute encoder's native unit: ROTATIONS.
        // radians / (2*pi radians per rotation) = rotations. Negative values are OK
        // because position wrapping (0 to 1) is enabled in SwerveModuleConfig.
        turnClosedLoopController.setSetpoint(
                angleRadians / turnRadiansPerEncoderRotation, ControlType.kPosition);
    }
}
