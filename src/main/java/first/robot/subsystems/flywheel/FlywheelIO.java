package first.robot.subsystems.flywheel;

/**
 * Flywheel hardware layer. Naming rule for all IO interfaces: set-Thing-Position/Velocity-Unit,
 * reset-Thing-Position, and SI unit suffixes (Meters, MetersPerSec, Radians, RadPerSec, Volts,
 * Amps). The ONE exception is this flywheel, which uses RPM because shooters are always talked
 * about in RPM.
 */
public interface FlywheelIO {
    // A simple data container for everything the flywheel reports back to our code
    class FlywheelIOStates {
        public double velocityRpm = 0.0;
        public double appliedVolts = 0.0;
        public double currentAmps = 0.0;
    }

    /** Updates the states object with the latest sensor readings. */
    default void updateStates(FlywheelIOStates states) {}

    /** Runs the flywheel at a raw open-loop voltage (for testing). */
    default void setVoltage(double volts) {}

    /** Commands the flywheel to spin at a target velocity in RPM. */
    default void setVelocityRpm(double targetRpm) {}
}
