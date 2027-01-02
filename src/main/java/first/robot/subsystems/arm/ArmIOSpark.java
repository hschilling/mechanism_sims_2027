package first.robot.subsystems.arm;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import first.robot.util.SparkFollowers;

/**
 * Real arm IO (IO layer) on a REV SPARK MAX, with an optional follower. Position control runs on
 * the SPARK. Units: radians, rad/s, volts, amps.
 *
 * <p>Gravity feedforward works differently here than in the other subsystems. The elevator and
 * flywheel set their feedforward (kG, kV) in the SPARK config. The arm does NOT use the SPARK's
 * kCos. REV's SPARK sim ignores kCosRatio and adds the full kCos volts at every angle, so in sim
 * the arm held far above its goal (for example 62.7 deg for a 45 deg goal). Instead, Java computes
 * kCosVolts * cos(setpoint angle) and sends it with each setpoint as the arbitrary feedforward.
 */
public class ArmIOSpark implements ArmIO {
    protected final ArmConfig config;
    protected final SparkMax motor;
    protected final RelativeEncoder encoder;
    protected final SparkClosedLoopController controller;
    // Second motor that copies the leader's output, or null if there is only one
    protected final SparkMax followerMotor;

    public ArmIOSpark(ArmConfig config) {
        this.config = config;
        motor = new SparkMax(config.canPort(), config.canId(), MotorType.kBrushless);
        encoder = motor.getEncoder();
        controller = motor.getClosedLoopController();

        motor.configure(
                config.sparkConfig(),
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);

        followerMotor =
                SparkFollowers.createFollower(
                        config.canPort(),
                        config.followerCanId(),
                        motor,
                        config.sparkConfig(),
                        config.followerInverted());

        // Assume the arm starts resting on the bottom hard stop (0.0 rad = horizontal)
        resetPosition(config.minAngleRadians());
    }

    @Override
    public void updateStates(ArmIOStates states) {
        double radPerRot = config.radiansPerMotorRotation();

        states.positionRadians = encoder.getPosition().get() * radPerRot;
        states.velocityRadPerSec = (encoder.getVelocity().get() / 60.0) * radPerRot;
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
    public void setPositionRadians(double targetRadians) {
        double targetRotations = targetRadians * config.motorRotationsPerRadian();
        // Gravity feedforward: full kCosVolts at horizontal (0 rad), zero at vertical.
        // Uses the SETPOINT angle (not the measured angle) so it does not jump with sensor noise.
        double gravityVolts = config.kCosVolts() * Math.cos(targetRadians);
        controller.setSetpoint(
                targetRotations, ControlType.kPosition, ClosedLoopSlot.kSlot0, gravityVolts);
    }

    @Override
    public void resetPosition(double positionRadians) {
        double rotations = positionRadians * config.motorRotationsPerRadian();
        encoder.setPosition(rotations);
    }
}
