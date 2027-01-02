package first.robot.subsystems.elevator;

/**
 * Elevator hardware layer interface (IO layer): {@code updateStates} plus setters. Units: meters,
 * m/s, volts, amps.
 */
public interface ElevatorIO {
    class ElevatorIOStates {
        public double positionMeters = 0.0;
        public double velocityMetersPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double currentAmps = 0.0;
    }

    /** Updates the states object with the latest sensor readings. */
    void updateStates(ElevatorIOStates states);

    /** Runs the elevator at a raw open-loop voltage (for testing). */
    void setVoltage(double volts);

    /** Commands the elevator to hold a target height in meters. */
    void setPositionMeters(double targetMeters);

    /** Resets position of the elevator encoder. */
    void resetPosition(double positionMeters);
}
