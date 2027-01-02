package first.robot.subsystems.drive;

import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

public record SwerveModuleConfig(
        CANPort canPort,
        int driveCanId,
        int turnCanId,
        double chassisAngularOffsetRadians,
        int drivePinionTeeth, // MAXSwerve pinion: 12T, 13T, or 14T. More teeth = faster
        double wheelDiameterMeters,
        DCMotor driveMotor, // Drive motor model (used for feedforward and the sims)
        DCMotor turnMotor, // Turn motor model (used by the sims)
        SparkFlexConfig driveConfig,
        SparkMaxConfig turnConfig) {
    // MAXSwerve drive gearing: 45 teeth on the wheel's bevel gear, 22 teeth on the
    // first-stage spur gear, 15 teeth on the bevel pinion.
    private static final double WHEEL_BEVEL_TEETH = 45.0;
    private static final double SPUR_TEETH = 22.0;
    private static final double BEVEL_PINION_TEETH = 15.0;

    /** Motor rotations per 1 wheel rotation (> 1 means the wheel turns slower). */
    public double driveReduction() {
        return (WHEEL_BEVEL_TEETH * SPUR_TEETH) / (drivePinionTeeth * BEVEL_PINION_TEETH);
    }

    public double wheelCircumferenceMeters() {
        return wheelDiameterMeters * Math.PI;
    }

    /** Meters the robot moves per 1 drive motor rotation. */
    public double driveMetersPerMotorRotation() {
        return wheelCircumferenceMeters() / driveReduction();
    }

    /** Meters per second per 1 drive motor RPM. */
    public double driveMetersPerSecPerMotorRpm() {
        return driveMetersPerMotorRotation() / 60.0;
    }

    /** Radians per rotation of the turn absolute encoder (it is on the module output). */
    public double turnRadiansPerEncoderRotation() {
        return 2.0 * Math.PI;
    }

    /** Drive motor free speed in rotations per second. */
    public double driveFreeSpeedRotationsPerSec() {
        return driveMotor.freeSpeed / (2.0 * Math.PI);
    }

    public static SwerveModuleConfig alpha(
            int driveCanId, int turnCanId, double chassisAngularOffsetRadians) {
        DCMotor driveMotor = DCMotor.getNeoVortex(1);
        DCMotor turnMotor = DCMotor.getNeo550(1);
        // Feed forward gain from the drive motor's free speed. The SPARK closed
        // loop runs in native units (RPM), so kV is volts per motor RPM.
        double nominalVoltage = 12.0;
        double freeSpeedRpm = Units.radiansPerSecondToRotationsPerMinute(driveMotor.freeSpeed);
        double driveVelocityFeedForward = nominalVoltage / freeSpeedRpm;

        SparkFlexConfig driveConfig = new SparkFlexConfig();
        SparkMaxConfig turnConfig = new SparkMaxConfig();
        driveConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(50);
        driveConfig
                .closedLoop
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                .pid(0.000, 0, 0)
                .outputRange(-1, 1)
                .feedForward
                .kV(driveVelocityFeedForward);

        turnConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(20);

        turnConfig.absoluteEncoder
                // This applies to REV Through Bore Encoder V2 (use kREV_ThroughBoreEncoder for
                // V1): TODO. I saw this in someone's code but it doesn't seem to exist. Not sure
                //  if it is important. Keeping it here for now
                // .apply(EncoderPreset.kREV_ThroughBoreEncoderV2)
                // Invert the turning encoder, since the output shaft rotates in the opposite
                // direction of the steering motor in the MAXSwerve SwerveModule.
                .inverted(true);

        turnConfig
                .closedLoop
                .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
                .pid(1, 0, 0)
                .outputRange(-1, 1)
                // Enable PID wrap around for the turning motor. This will allow the PID
                // controller to go through 0 to get to the setpoint i.e. going from 350 degrees
                // to 10 degrees will go through 0 rather than the other direction which is a
                // longer route. The range is in native units (rotations).
                .positionWrappingEnabled(true)
                .positionWrappingInputRange(0, 1);

        return new SwerveModuleConfig(
                CANPort.CAN_S0,
                driveCanId,
                turnCanId,
                chassisAngularOffsetRadians,
                14, // pinion teeth
                0.0762, // 3 inch wheel
                driveMotor,
                turnMotor,
                driveConfig,
                turnConfig);
    }
}
