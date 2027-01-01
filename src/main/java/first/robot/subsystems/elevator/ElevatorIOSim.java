package first.robot.subsystems.elevator;

import com.revrobotics.sim.SparkMaxSim;
import first.robot.Constants;
import first.robot.util.SimBattery;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.system.RobotController;

/**
 * Simulated elevator IO (sim layer). Extends {@link ElevatorIOSpark} so the real SPARK
 * configuration runs in sim, wrapped in REV's {@code SparkMaxSim} and driven by an {@code
 * ElevatorSim}. Units: meters, m/s, volts, amps.
 */
public class ElevatorIOSim extends ElevatorIOSpark {
    private final SparkMaxSim sparkSim;
    private final ElevatorSim elevatorSim;

    public ElevatorIOSim(ElevatorConfig config) {
        super(config); // Applies Alpha/Beta's exact SparkMaxConfig!

        sparkSim = new SparkMaxSim(motor, config.motor());
        // The reset inside super() ran before sparkSim existed, so repeat it now.
        resetPosition(config.minHeightMeters());

        elevatorSim =
                new ElevatorSim(
                        config.motor(),
                        config.gearRatio(),
                        config.carriageMassKg(),
                        config.drumRadiusMeters(),
                        config.minHeightMeters(),
                        config.maxHeightMeters(),
                        true, // Simulate gravity!
                        config.minHeightMeters() // Starting height (meters)
                        );
    }

    /**
     * Resets the elevator height. REV's SPARK simulator keeps its OWN position and copies it onto
     * the encoder every time iterate() runs, so resetting only the encoder (what the real code
     * does) gets undone on the next loop. Reset the simulator's position too.
     */
    @Override
    public void resetPosition(double positionMeters) {
        super.resetPosition(positionMeters);
        // sparkSim is null when this is called from the parent constructor, before this class
        // has finished building.
        if (sparkSim != null) {
            sparkSim.setPosition(positionMeters * config.motorRotationsPerMeter());
        }
    }

    @Override
    public void updateStates(ElevatorIOStates states) {
        // 1. Read simulated battery voltage
        double busVoltage = RobotController.getBatteryVoltage();

        // 2. Feed SPARK MAX output voltage into the elevator physics model
        //    Save the duty cycle now: iterate() below changes it for the next loop.
        double dutyCycle = sparkSim.getAppliedOutput(); // -1 to 1
        double appliedVolts = dutyCycle * busVoltage;
        elevatorSim.setInputVoltage(appliedVolts);

        // 3. Step physics forward by 20 ms
        elevatorSim.update(Constants.LOOP_PERIOD_SECONDS);

        // 4. Convert linear velocity (m/s) -> native motor shaft RPM for SparkMaxSim
        double motorRpm = elevatorSim.getVelocity() * config.motorRotationsPerMeter() * 60.0;
        sparkSim.iterate(motorRpm, busVoltage, Constants.LOOP_PERIOD_SECONDS);

        // 5. Add the elevator's battery current to the battery total. Robot.simulationPeriodic()
        //    sags the battery once per loop using the sum of ALL mechanisms and the drive.
        //    SimBattery turns motor current into battery current with the duty cycle.
        SimBattery.addMotorCurrent(elevatorSim.getCurrentDraw(), dutyCycle);

        // 6. Populate states using the exact same getters & meter conversions as the real robot
        super.updateStates(states);
    }
}
