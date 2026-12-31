
package first.robot.subsystems.elevator;

public interface ElevatorIO {
    class ElevatorIOStates {
        public double positionMeters = 0.0;
        public double velocityMetersPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double currentAmps = 0.0;
    }

    /** Updates the states object with the latest sensor readings. */
    default void updateStates(ElevatorIOStates states) {
    }

    /** Runs the elevator at a raw open-loop voltage (for testing). */
    default void setVoltage(double volts) {
    }

    /** Commands the elevator to hold a target height in meters. */
    default void setPositionMeters(double targetMeters) {
    }

    // In ElevatorIO.java
    default void resetPosition(double positionMeters) {
    }
}
