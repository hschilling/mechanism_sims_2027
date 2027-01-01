package first.robot.subsystems.drive;

import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.Constants.ModuleConstants;
import org.wpilib.hardware.bus.CANPort;

public record SwerveModuleConfig(
        CANPort canPort,
        int driveCanId,
        int turnCanId,
        double chassisAngularOffset,
        SparkFlexConfig driveConfig,
        SparkMaxConfig turnConfig) {

    public static SwerveModuleConfig alpha(
            int driveCanId, int turnCanId, double chassisAngularOffset) {
        // Use module constants to calculate the feed forward gain. The SPARK closed
        // loop runs in native units (RPM), so kV is volts per motor RPM.
        double nominalVoltage = 12.0;
        double drivingVelocityFeedForward =
                nominalVoltage / (ModuleConstants.DRIVING_MOTOR_FREE_SPEED_RPS * 60.0);

        SparkFlexConfig drivingConfig = new SparkFlexConfig();
        SparkMaxConfig turningConfig = new SparkMaxConfig();
        drivingConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(50);
        drivingConfig
                .closedLoop
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                // These are example gains you may need to them for your own robot!
                .pid(0.000, 0, 0)
                .outputRange(-1, 1)
                .feedForward
                .kV(drivingVelocityFeedForward);

        turningConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(20);

        turningConfig.absoluteEncoder
                // This applies to REV Through Bore Encoder V2 (use kREV_ThroughBoreEncoder for
                // V1):
                // .apply(EncoderPreset.kREV_ThroughBoreEncoderV2)
                // Invert the turning encoder, since the output shaft rotates in the opposite
                // direction of the steering motor in the MAXSwerve SwerveModule.
                .inverted(true);

        turningConfig
                .closedLoop
                .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
                // These are example gains you may need to them for your own robot!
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
                chassisAngularOffset,
                drivingConfig,
                turningConfig);
    }
}
