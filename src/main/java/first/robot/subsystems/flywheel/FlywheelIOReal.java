
package first.robot.subsystems.flywheel;

import org.wpilib.telemetry.Telemetry;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

public class FlywheelIOReal implements FlywheelIO {
    // 'protected' so FlywheelIOSim can access them in Step 3!
    protected final SparkMax motor;
    protected final RelativeEncoder encoder;

    protected final SparkClosedLoopController controller;

    public FlywheelIOReal(FlywheelConfig config) {
        // REVLib 2027: SparkMax constructor takes a CANPort first
        motor = new SparkMax(config.canPort(), config.canId(), MotorType.kBrushless);
        encoder = motor.getEncoder();

        // Apply the exact config from FlywheelConfig
        motor.configure(
                config.sparkConfig(),
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
        controller = motor.getClosedLoopController();

    }

    @Override
    public void updateInputs(FlywheelIOInputs inputs) {
        inputs.velocityRpm = encoder.getVelocity().get();
        inputs.appliedVolts = motor.getAppliedOutput().get() * motor.getBusVoltage().get();
        inputs.currentAmps = motor.getOutputCurrent().get();

        Telemetry.log("motor.getAppliedOutput()", motor.getAppliedOutput().get());
        Telemetry.log("motor.getBusVoltage()", motor.getBusVoltage().get());
    }

    @Override
    public void setVoltage(double volts) {
        System.out.println("set voltage");
        motor.setVoltage(volts);
    }


   @Override
    public void setVelocityRpm(double targetRpm) {
        controller.setSetpoint(targetRpm, ControlType.kVelocity);
    }


}
