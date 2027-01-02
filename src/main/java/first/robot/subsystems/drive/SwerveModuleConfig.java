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
        double chassisAngularOffsetRadians,
        SparkFlexConfig driveConfig,
        SparkMaxConfig turnConfig) {

    public static SwerveModuleConfig alpha(
            int driveCanId, int turnCanId, double chassisAngularOffsetRadians) {
        // Use module constants to calculate the feed forward gain. The SPARK closed
        // loop runs in native units (RPM), so kV is volts per motor RPM.
        double nominalVoltage = 12.0;
        double driveVelocityFeedForward =
                nominalVoltage / (ModuleConstants.DRIVE_MOTOR_FREE_SPEED_RPS * 60.0);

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
                driveConfig,
                turnConfig);
    }
}
