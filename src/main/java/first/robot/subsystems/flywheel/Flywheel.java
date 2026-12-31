
package first.robot.subsystems.flywheel;

import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.telemetry.Telemetry;

public class Flywheel extends SubsystemBase {
    private final FlywheelIO io;
    private final FlywheelIO.FlywheelIOInputs inputs = new FlywheelIO.FlywheelIOInputs();
    private double targetRpm = 0.0;
private final FlywheelVisual visual = new FlywheelVisual("Flywheel/Mechanism");
    public Flywheel(FlywheelIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // 1. Read the latest sensor data from hardware (or sim)
        io.updateInputs(inputs);

        // 2. Log to WPILib 2027 Telemetry so we can graph it in Glass
        Telemetry.log("Flywheel/VelocityRPM", inputs.velocityRpm);
        Telemetry.log("Flywheel/AppliedVolts", inputs.appliedVolts);
        Telemetry.log("Flywheel/CurrentAmps", inputs.currentAmps);
        Telemetry.log("Flywheel/TargetRPM", targetRpm);

        visual.update(inputs.velocityRpm, targetRpm);
    }

    /**
     * Runs the flywheel at a fixed voltage while the command is active, then stops.
     */
    public Command runVoltageCommand(double volts) {
        return startEnd(
                () -> io.setVoltage(volts),
                () -> io.setVoltage(0.0));
    }

    public Command runVelocityCommand(double rpm) {
        return startEnd(
                () -> {
                    targetRpm = rpm;
                    io.setVelocityRpm(rpm);
                },
                () -> {
                    targetRpm = 0.0;
                    io.setVoltage(0.0);
                });
    }

}
