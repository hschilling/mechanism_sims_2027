
package first.robot.subsystems.arm;

public interface ArmIO {
    class ArmIOStates {
        public double positionRadians = 0.0;
        public double velocityRadPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double currentAmps = 0.0;
    }

    /** Updates the states object with the latest sensor readings. */
    default void updateStates(ArmIOStates states) {
    }

    /** Runs the arm at a raw open-loop voltage (for testing). */
    default void setVoltage(double volts) {
    }

    /**
     * Resets the relative encoder to a known angle in radians (e.g., 0.0 at
     * horizontal).
     */
    default void resetPosition(double positionRadians) {
    }

    /** Commands the arm to hold a target angle in radians. */
    default void setPositionRadians(double targetRadians) {
    }

}
