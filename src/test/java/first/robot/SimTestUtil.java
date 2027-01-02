package first.robot;

import first.robot.util.SimBattery;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

/**
 * Shared setup for tests that run robot code in simulation. A test builds a subsystem with its Sim
 * IO, schedules a command, calls {@link #runFor(double)}, then checks the result.
 */
public final class SimTestUtil {
    private SimTestUtil() {
        // static helper only
    }

    /**
     * Starts the simulated hardware layer (HAL) and enables the robot. Call once per test class.
     */
    public static void startEnabledSim() {
        HAL.initialize();
        DriverStationSim.setDsAttached(true);
        setEnabled(true);
    }

    /**
     * Enables or disables the simulated robot, like pressing Enable/Disable in the Driver Station.
     */
    public static void setEnabled(boolean enabled) {
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    /**
     * Runs the robot loop for the given time, one 20 ms loop at a time. Each loop does what Robot
     * does in sim: run the commands and subsystem periodic() methods, then sag the battery.
     */
    public static void runFor(double seconds) {
        int loops = (int) Math.round(seconds / Constants.LOOP_PERIOD_SECONDS);
        for (int i = 0; i < loops; i++) {
            DriverStationSim.notifyNewData();
            CommandScheduler.getInstance().run();
            SimBattery.update();
        }
    }
}
