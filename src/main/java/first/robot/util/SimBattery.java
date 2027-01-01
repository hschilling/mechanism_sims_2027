package first.robot.util;

import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.RoboRioSim;

/**
 * The simulated robot battery. SIM ONLY: the real robot never calls this.
 *
 * <p>
 * Every sim IO class (arm, elevator, flywheel, swerve modules) calls
 * {@link #addMotorCurrent(double, double)} from its {@code updateStates()}. Then
 * {@code Robot.simulationPeriodic()} calls {@link #update()} once per loop,
 * which sags the battery voltage by the TOTAL current and starts the next
 * loop's total at zero.
 *
 * <p>
 * Why one shared total? If each mechanism set the battery voltage itself, each
 * one would overwrite the last, and the battery would only feel whichever
 * mechanism ran last.
 *
 * <p>
 * Order each loop: subsystem {@code periodic()} (which calls
 * {@code updateStates()}) runs inside {@code robotPeriodic()}, and
 * {@code simulationPeriodic()} runs after it. So all currents are added before
 * {@link #update()} uses them. The new voltage is read by every mechanism on
 * the NEXT loop through {@code RobotController.getBatteryVoltage()}.
 */
public final class SimBattery {
    // Sum of all currents added this loop, in amps.
    private static double totalCurrentAmps = 0.0;

    private SimBattery() {
        // static helper only
    }

    /**
     * Adds one motor's BATTERY current to this loop's total.
     *
     * <p>
     * Motor current is not battery current. The motor controller switches the
     * battery on and off about 20,000 times a second; a duty cycle of 0.25 means
     * "on" 25% of the time. The motor's windings are coils, so the motor current
     * keeps flowing the whole time, looping through the controller while the
     * battery is switched off. The battery only supplies it during the "on"
     * part. So:
     *
     * <pre>
     * battery amps = motor amps * duty cycle
     * </pre>
     *
     * Example: a NEO holding an arm still at 2 V draws about 17.5 A in the motor,
     * but only about 17.5 * (2 / 12) = 2.9 A from the battery. Power matches:
     * 2 V * 17.5 A = 12 V * 2.9 A = 35 W. At full output (duty cycle 1) the two
     * currents are equal.
     *
     * <p>
     * (WPILib 2027 Beta+ sims have getSupplyCurrent(), which does this same
     * multiply.)
     *
     * @param motorAmps motor (stator) current in amps, what the WPILib physics
     *                  sims' getCurrentDraw() returns
     * @param dutyCycle the controller's applied output, -1 to 1, that the physics
     *                  used this loop
     */
    public static void addMotorCurrent(double motorAmps, double dutyCycle) {
        // The sign is ignored: current flowing back (the motor acting as a
        // generator) is counted as draw, so the battery never reads above 12 V.
        double batteryAmps = Math.abs(motorAmps * dutyCycle);
        // Skip NaN or infinity so one bad reading can't break the battery voltage
        // that every mechanism reads.
        if (Double.isFinite(batteryAmps)) {
            totalCurrentAmps += batteryAmps;
        }
    }

    /**
     * Sets the simulated battery voltage from this loop's total current, then
     * resets the total. Call once per loop from {@code Robot.simulationPeriodic()}.
     */
    public static void update() {
        // 12 V battery with 0.020 ohm internal resistance:
        // volts = 12 - totalAmps * 0.020 (never below 0)
        // (In WPILib 2027 Beta+, RoboRioSim -> SystemcoreSim.)
        RoboRioSim.setVInVoltage(BatterySim.calculateDefaultBatteryLoadedVoltage(totalCurrentAmps));
        totalCurrentAmps = 0.0;
    }
}
