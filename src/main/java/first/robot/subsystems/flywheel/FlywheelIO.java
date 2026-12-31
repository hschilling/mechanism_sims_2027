
package first.robot.subsystems.flywheel;

public interface FlywheelIO {
    // A simple data container for everything the flywheel reports back to our code
    class FlywheelIOInputs {
        public double velocityRpm = 0.0;
        public double appliedVolts = 0.0;
        public double currentAmps = 0.0;
    }

    /** Updates the inputs object with the latest sensor readings. */
    default void updateInputs(FlywheelIOInputs inputs) {}

    /** Runs the flywheel at a raw open-loop voltage (for testing). */
    default void setVoltage(double volts) {}


   /** Commands the flywheel to spin at a target velocity in RPM. */
    default void setVelocityRpm(double targetRpm) {}


}

