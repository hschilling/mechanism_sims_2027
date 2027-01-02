package first.robot.subsystems.arm;

/**
 * Arm hardware layer interface (IO layer): {@code updateStates} plus setters. Units: radians,
 * rad/s, volts, amps.
 */
public interface ArmIO {
    class ArmIOStates {
        public double positionRadians = 0.0;
        public double velocityRadPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double currentAmps = 0.0;
    }

    /** Updates the states object with the latest sensor readings. */
    void updateStates(ArmIOStates states);

    /** Runs the arm at a raw open-loop voltage (for testing). */
    void setVoltage(double volts);

    /** Commands the arm to hold a target angle in radians. */
    void setPositionRadians(double targetRadians);

    /** Resets the relative encoder to a known angle in radians (e.g., 0.0 at horizontal). */
    void resetPosition(double positionRadians);
}
