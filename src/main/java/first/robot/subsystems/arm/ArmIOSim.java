
package first.robot.subsystems.arm;

import com.revrobotics.sim.SparkMaxSim;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;
import first.robot.Constants;

public class ArmIOSim extends ArmIOReal {
    private final SparkMaxSim sparkSim;
    private final SingleJointedArmSim armSim;

    public ArmIOSim(ArmConfig config) {
        super(config); // Applies Alpha/Beta's exact SparkMaxConfig!

        sparkSim = new SparkMaxSim(motor, config.motor());

        armSim = new SingleJointedArmSim(
            config.motor(),
            config.gearRatio(),
            config.moiKgMetersSq(),
            config.armLengthMeters(),
            config.minAngleRadians(),
            config.maxAngleRadians(),
            true,                     // Simulate gravity!
            config.minAngleRadians()  // Starting angle (0.0 rad = horizontal)
        );
    }

    @Override
    public void updateStates(ArmIOStates states) {
        // 1. Read simulated battery voltage
        double busVoltage = RobotController.getBatteryVoltage();

        // 2. Feed SPARK MAX output voltage into the arm physics model
        double appliedVolts = sparkSim.getAppliedOutput() * busVoltage;
        armSim.setInputVoltage(appliedVolts);

        // 3. Step physics forward by 20 ms
        armSim.update(Constants.kLoopPeriodSeconds);

        // 4. Convert angular velocity (rad/s) -> native motor shaft RPM for SparkMaxSim
        double motorRpm = armSim.getVelocity() * config.motorRotationsPerRadian() * 60.0;
        sparkSim.iterate(motorRpm, busVoltage, Constants.kLoopPeriodSeconds);

        // 5. Simulate battery voltage sag
        //    (In WPILib 2027 Beta+, RoboRioSim -> SystemcoreSim, getCurrentDraw() -> getSupplyCurrent())
        RoboRioSim.setVInVoltage(
            BatterySim.calculateDefaultBatteryLoadedVoltage(armSim.getCurrentDraw())
        );

        // 6. Populate states using the exact same getters & conversions as the real robot
        super.updateStates(states);
    }
}

