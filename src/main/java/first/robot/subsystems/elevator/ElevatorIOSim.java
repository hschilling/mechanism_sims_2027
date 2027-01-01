
package first.robot.subsystems.elevator;

import com.revrobotics.sim.SparkMaxSim;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.RobotController;
import first.robot.Constants;

public class ElevatorIOSim extends ElevatorIOReal {
    private final SparkMaxSim sparkSim;
    private final ElevatorSim elevatorSim;

    public ElevatorIOSim(ElevatorConfig config) {
        super(config); // Applies Alpha/Beta's exact SparkMaxConfig!

        sparkSim = new SparkMaxSim(motor, config.motor());

        elevatorSim = new ElevatorSim(
            config.motor(),
            config.gearRatio(),
            config.carriageMassKg(),
            config.drumRadiusMeters(),
            config.minHeightMeters(),
            config.maxHeightMeters(),
            true, // Simulate gravity!
            0.0   // Starting height (meters)
        );
    }

    @Override
    public void updateStates(ElevatorIOStates states) {
        // 1. Read simulated battery voltage
        double busVoltage = RobotController.getBatteryVoltage();

        // 2. Feed SPARK MAX output voltage into the elevator physics model
        double appliedVolts = sparkSim.getAppliedOutput() * busVoltage;
        elevatorSim.setInputVoltage(appliedVolts);

        // 3. Step physics forward by 20 ms
        elevatorSim.update(Constants.kLoopPeriodSeconds);

        // 4. Convert linear velocity (m/s) -> native motor shaft RPM for SparkMaxSim
        double motorRpm = elevatorSim.getVelocity() * config.motorRotationsPerMeter() * 60.0;
        sparkSim.iterate(motorRpm, busVoltage, Constants.kLoopPeriodSeconds);

        // 5. Simulate battery voltage sag
        //    (In WPILib 2027 Beta+, RoboRioSim -> SystemcoreSim, getCurrentDraw() -> getSupplyCurrent())
        RoboRioSim.setVInVoltage(
            BatterySim.calculateDefaultBatteryLoadedVoltage(elevatorSim.getCurrentDraw())
        );

        // 6. Populate states using the exact same getters & meter conversions as the real robot
        super.updateStates(states);
    }
}

