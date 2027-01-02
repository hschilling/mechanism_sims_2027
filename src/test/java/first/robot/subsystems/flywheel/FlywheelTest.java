package first.robot.subsystems.flywheel;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.SimTestUtil;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;

/**
 * Example 3: a simulation test of a command that keeps running (runVelocityCommand holds speed
 * until it is canceled). Checks the result while the command runs, then again after it ends.
 */
class FlywheelTest {
    private static Flywheel flywheel;

    @BeforeAll
    static void setUp() {
        SimTestUtil.startEnabledSim();
        flywheel = new Flywheel(new FlywheelIOSim(FlywheelConfig.alpha()));
    }

    // This test FOUND a problem. With kV only (P = 0) the sim flywheel settled at about 3052 RPM,
    // outside the 50 RPM tolerance. It was "at speed" only while passing through 3000 RPM. Alpha's
    // P gain fixed it.
    @Test
    void reachesTargetSpeedAndStaysThere() {
        Command spinUp = flywheel.runVelocityCommand(3000.0);
        CommandScheduler.getInstance().schedule(spinUp);

        SimTestUtil.runFor(5.0);
        assertTrue(flywheel.atSpeed(), "flywheel did not reach 3000 RPM within 5 s");

        // Check AGAIN later. One check can pass by luck while the speed is still drifting.
        SimTestUtil.runFor(3.0);
        assertTrue(flywheel.atSpeed(), "flywheel drifted away from 3000 RPM");

        // Ending the command must stop the flywheel, so it is no longer "at speed"
        spinUp.cancel();
        SimTestUtil.runFor(0.1);
        assertFalse(flywheel.atSpeed(), "flywheel still at speed after its command ended");
    }
}
