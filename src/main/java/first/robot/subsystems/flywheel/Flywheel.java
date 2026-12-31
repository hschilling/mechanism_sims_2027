
package first.robot.subsystems.flywheel;

import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;

public class Flywheel extends SubsystemBase {
    private final FlywheelIO io;
    private final FlywheelIO.FlywheelIOInputs inputs = new FlywheelIO.FlywheelIOInputs();
    private double targetRpm = 0.0;
    private final Mechanism2d mech = new Mechanism2d(2, 2);
    private final MechanismRoot2d root = mech.getRoot("FlywheelCenter", 1, 1);
    private final MechanismLigament2d spoke = root.append(
            new MechanismLigament2d("Spoke", 0.5, 0));
    private double visualAngleDeg = 0.0;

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
        // Advance the visual angle based on RPM (RPM -> deg/sec -> deg per 0.02s loop)
        double degPerSec = inputs.velocityRpm * 360.0 / 60.0;
        visualAngleDeg = (visualAngleDeg + degPerSec * 0.02) % 360.0;
        spoke.setAngle(visualAngleDeg);
        Telemetry.log("Flywheel/Visual", mech);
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
