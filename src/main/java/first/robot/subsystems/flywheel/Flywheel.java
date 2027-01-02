package first.robot.subsystems.flywheel;

import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.telemetry.Telemetry;

/**
 * Flywheel subsystem (subsystem layer). Holds a target speed while a command runs and stops when it
 * ends. Reads sensors only from {@link FlywheelIO.FlywheelIOStates}. Units: RPM, the one documented
 * exception to SI.
 */
public class Flywheel extends SubsystemBase {
    private final FlywheelIO io;
    private final FlywheelIO.FlywheelIOStates states = new FlywheelIO.FlywheelIOStates();
    private static final double AT_SPEED_TOLERANCE_RPM = 50.0;

    private double goalRpm = 0.0;
    private final FlywheelVisual visual = new FlywheelVisual("Flywheel/Mechanism");

    public Flywheel(FlywheelIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // 1. Read the latest sensor data from hardware (or sim)
        io.updateStates(states);

        // 2. Log to WPILib 2027 Telemetry so we can graph it in Glass
        Telemetry.log("Flywheel/VelocityRPM", states.velocityRpm);
        Telemetry.log("Flywheel/AppliedVolts", states.appliedVolts);
        Telemetry.log("Flywheel/CurrentAmps", states.currentAmps);
        Telemetry.log("Flywheel/GoalRPM", goalRpm);

        visual.update(states.velocityRpm, goalRpm, atSpeed());
    }

    /** Runs the flywheel at a fixed voltage while the command is active, then stops. */
    public Command runVoltageCommand(double volts) {
        return startEnd(() -> io.setVoltage(volts), () -> io.setVoltage(0.0));
    }

    /** True when a target speed is set and the flywheel is within tolerance of it. */
    public boolean atSpeed() {
        return goalRpm > 0.0 && Math.abs(states.velocityRpm - goalRpm) <= AT_SPEED_TOLERANCE_RPM;
    }

    /** Spins up to the target RPM and holds it while the command runs; stops when it ends. */
    public Command runVelocityCommand(double rpm) {
        return startEnd(
                () -> {
                    goalRpm = rpm;
                    io.setVelocityRpm(rpm);
                },
                () -> {
                    goalRpm = 0.0;
                    io.setVoltage(0.0);
                });
    }
}
