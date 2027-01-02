package first.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.SimTestUtil;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;

/** Simulation test of the real Elevator with ElevatorIOSim. */
class ElevatorTest {
    private static Elevator elevator;
    private static ElevatorConfig config;

    @BeforeAll
    static void setUp() {
        SimTestUtil.startEnabledSim();
        config = ElevatorConfig.alpha();
        elevator = new Elevator(new ElevatorIOSim(config), config);
    }

    /**
     * Regression test for bug B3 (FINAL_PASS_REVIEW.md). The max height is past the soft limit, so
     * the wait command never ended. The goal is now clamped to the soft limit, so it must end.
     */
    @Test
    void goToMaxHeightAndWaitCommandFinishes() {
        Command command = elevator.goToHeightAndWaitCommand(config.maxHeightMeters());
        CommandScheduler.getInstance().schedule(command);

        SimTestUtil.runFor(10.0);

        assertTrue(!command.isScheduled(), "goToHeightAndWaitCommand(max) never finished");
    }
}
