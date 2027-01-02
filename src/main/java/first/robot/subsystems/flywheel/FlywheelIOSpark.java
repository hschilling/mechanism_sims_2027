package first.robot.subsystems.flywheel;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import first.robot.util.SparkFollowers;

/**
 * Real flywheel IO (IO layer) on a REV SPARK MAX, with an optional follower. Velocity control runs
 * on the SPARK. Units: RPM, volts, amps.
 */
public class FlywheelIOSpark implements FlywheelIO {
    protected final FlywheelConfig config;
    protected final SparkMax motor;
    protected final RelativeEncoder encoder;

    protected final SparkClosedLoopController controller;
    // Second motor that copies the leader's output, or null if there is only one
    protected final SparkMax followerMotor;

    public FlywheelIOSpark(FlywheelConfig config) {
        this.config = config;
        // REVLib 2027: SparkMax constructor takes a CANPort first
        motor = new SparkMax(config.canPort(), config.canId(), MotorType.kBrushless);
        encoder = motor.getEncoder();

        // Apply the exact config from FlywheelConfig
        motor.configure(
                config.sparkConfig(),
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
        controller = motor.getClosedLoopController();

        followerMotor =
                SparkFollowers.createFollower(
                        config.canPort(),
                        config.followerCanId(),
                        motor,
                        config.sparkConfig(),
                        config.followerInverted());
    }

    @Override
    public void updateStates(FlywheelIOStates states) {
        // The SPARK reports motor RPM; convert to flywheel RPM
        states.velocityRpm = encoder.getVelocity().get() / config.gearRatio();
        states.appliedVolts = motor.getAppliedOutput().get() * motor.getBusVoltage().get();
        // Total current for the mechanism: leader plus follower (if there is one)
        states.currentAmps = motor.getOutputCurrent().get();
        if (followerMotor != null) {
            states.currentAmps += followerMotor.getOutputCurrent().get();
        }
    }

    @Override
    public void setVoltage(double volts) {
        motor.setVoltage(volts);
    }

    @Override
    public void setVelocityRpm(double targetRpm) {
        // The SPARK wants motor RPM; convert from flywheel RPM
        controller.setSetpoint(targetRpm * config.gearRatio(), ControlType.kVelocity);
    }
}
