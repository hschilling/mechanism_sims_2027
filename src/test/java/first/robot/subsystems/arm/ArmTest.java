package first.robot.subsystems.arm;

import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.SimTestUtil;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.util.Units;

/**
 * Example 2: a simulation test. Builds the real Arm subsystem with ArmIOSim (the same code the sim
 * GUI runs), commands it, runs the robot loop for a few seconds, then checks where it ended up.
 */
class ArmTest {
    // Shared by every test in this class. REVLib allows only one SparkMax per CAN ID per JVM, so
    // the arm is built once in @BeforeAll, not once per test.
    private static Arm arm;
    // Latest arm angle, copied from the IO layer (Arm has no public getter for it)
    private static double angleRadians = 0.0;

    @BeforeAll
    static void setUp() {
        SimTestUtil.startEnabledSim();
        ArmConfig config = ArmConfig.alpha();
        arm =
                new Arm(
                        new ArmIOSim(config) {
                            @Override
                            public void updateStates(ArmIOStates states) {
                                super.updateStates(states);
                                angleRadians = states.positionRadians;
                            }
                        },
                        config);
    }

    /**
     * Regression test for bug B1 (FINAL_PASS_REVIEW.md). When the SPARK's kCos was used, the sim
     * arm held far above its goal (62.7 deg for a 45 deg goal). It must hold every goal.
     *
     * <p>@ParameterizedTest runs this method once per value in @ValueSource, in order. The arm
     * starts each run wherever the previous run left it.
     */
    @ParameterizedTest
    @ValueSource(doubles = {10.0, 30.0, 45.0, 60.0, 90.0, 110.0})
    void holdsGoalAngle(double goalDegrees) {
        CommandScheduler.getInstance()
                .schedule(arm.goToAngleCommand(Units.degreesToRadians(goalDegrees)));

        // Long enough for the profile to finish and the arm to settle. Measured: alpha's low P
        // (0.02) takes about 4 s to get within 2 deg near vertical (60 -> 90 deg).
        SimTestUtil.runFor(5.0);

        // atGoal() is the same check goToAngleAndWaitCommand uses (within 2 degrees)
        assertTrue(arm.atGoal(), "arm did not hold " + goalDegrees + " deg");
    }

    /**
     * Regression test for bug B2 (FINAL_PASS_REVIEW.md). The SPARK kept its old position setpoint
     * while disabled, so the arm drove back to the old goal on re-enable, with no command running.
     */
    @Test
    void doesNotMoveAfterDisableAndReenableWithNoCommand() {
        CommandScheduler.getInstance().schedule(arm.goToAngleCommand(Units.degreesToRadians(45.0)));
        SimTestUtil.runFor(5.0);

        // Disable long enough for the arm to fall, then enable again. No command is scheduled.
        SimTestUtil.setEnabled(false);
        SimTestUtil.runFor(5.0);
        SimTestUtil.setEnabled(true);
        SimTestUtil.runFor(1.0);

        double degrees = Units.radiansToDegrees(angleRadians);
        assertTrue(degrees < 10.0, "arm drove back up to " + degrees + " deg after re-enable");
    }
}
