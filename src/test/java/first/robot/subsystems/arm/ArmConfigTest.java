package first.robot.subsystems.arm;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

/**
 * Example 1: a plain math test. No simulation, no HAL, no commands. These are the fastest and
 * simplest tests to write: call a method, compare the answer to one you worked out by hand.
 */
class ArmConfigTest {
    // Doubles are rarely exactly equal, so assertEquals takes an allowed error as its last value
    private static final double TOLERANCE = 1e-9;

    @Test
    void oneArmRotationIsGearRatioMotorRotations() {
        ArmConfig config = ArmConfig.alpha();

        // One full arm rotation is 2*pi radians. At 50:1 that should be 50 motor rotations.
        double motorRotations = 2.0 * Math.PI * config.motorRotationsPerRadian();

        assertEquals(config.gearRatio(), motorRotations, TOLERANCE);
    }

    @Test
    void unitConversionsUndoEachOther() {
        ArmConfig config = ArmConfig.alpha();

        // Converting radians -> motor rotations -> radians must give back what we started with
        double startRadians = 1.234;
        double motorRotations = startRadians * config.motorRotationsPerRadian();
        double backToRadians = motorRotations * config.radiansPerMotorRotation();

        assertEquals(startRadians, backToRadians, TOLERANCE);
    }
}
