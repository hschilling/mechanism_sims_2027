
package first.robot.subsystems.elevator;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

public class ElevatorIOReal implements ElevatorIO {
    protected final ElevatorConfig config;
    protected final SparkMax motor;
    protected final RelativeEncoder encoder;
    protected final SparkClosedLoopController controller;

    public ElevatorIOReal(ElevatorConfig config) {
        this.config = config;
        motor = new SparkMax(config.canPort(), config.canId(), MotorType.kBrushless);
        encoder = motor.getEncoder();

        motor.configure(
                config.sparkConfig(),
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
        controller = motor.getClosedLoopController();
        // Assume the elevator starts resting on the bottom hard stop
        resetPosition(0.0);
    }

    @Override
    public void updateStates(ElevatorIOStates states) {
        // REVLib 2027 encoders report native motor rotations and RPM; convert to meters
        // & m/s here
        double metersPerRot = config.metersPerMotorRotation();

        states.positionMeters = encoder.getPosition().get() * metersPerRot;
        states.velocityMetersPerSec = (encoder.getVelocity().get() / 60.0) * metersPerRot;
        states.appliedVolts = motor.getAppliedOutput().get() * motor.getBusVoltage().get();
        states.currentAmps = motor.getOutputCurrent().get();
    }

    @Override
    public void setVoltage(double volts) {
        motor.setVoltage(volts);
    }

    @Override
    public void setPositionMeters(double targetMeters) {
        // Convert meters -> native motor rotations before sending to the SPARK MAX
        double targetRotations = targetMeters * config.motorRotationsPerMeter();
        controller.setSetpoint(targetRotations, ControlType.kPosition);
    }

    @Override
    public void resetPosition(double positionMeters) {
        double rotations = positionMeters * config.motorRotationsPerMeter();
        encoder.setPosition(rotations);
    }
}
