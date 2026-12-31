
package first.robot.subsystems.flywheel;

import com.revrobotics.sim.SparkMaxSim;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.math.system.Models;

import org.wpilib.math.util.Units;
import org.wpilib.simulation.BatterySim;
import org.wpilib.system.RobotController;

public class FlywheelIOSim extends FlywheelIOReal {
    private final SparkMaxSim sparkSim;
    private final FlywheelSim flywheelSim;
    private final double gearRatio;

    public FlywheelIOSim(FlywheelConfig config) {
        super(config); // Runs FlywheelIOReal's constructor with Alpha's exact SparkMaxConfig!
        this.gearRatio = config.gearRatio();

        // 1. Wrap our real SparkMax in a SparkMaxSim
        sparkSim = new SparkMaxSim(motor, config.motor());

        // 2. Build the WPILib 2027 Flywheel physics model
        flywheelSim = new FlywheelSim(
                Models.flywheelFromPhysicalConstants(
                        config.motor(),
                        config.moiKgMetersSq(),
                        config.gearRatio()),
                config.motor());
    }

    @Override
    public void updateInputs(FlywheelIOInputs inputs) {
        // 1. Read the current simulated battery voltage
        double busVoltage = RobotController.getBatteryVoltage();

        // 2. Feed what the SPARK MAX is outputting into the flywheel physics model
        double appliedVolts = sparkSim.getAppliedOutput() * busVoltage;
        flywheelSim.setInputVoltage(appliedVolts);

        // 3. Step the physics forward by one 20 ms robot loop
        flywheelSim.update(0.02);

        // 4. Convert flywheel rad/s -> motor shaft RPM and tick the simulated SPARK MAX
        double flywheelRpm = Units.radiansPerSecondToRotationsPerMinute(
                flywheelSim.getAngularVelocity());
        double motorRpm = flywheelRpm * this.gearRatio;
        sparkSim.iterate(motorRpm, busVoltage, 0.02);

        // 5. (Optional) Simulate battery voltage sag from the flywheel's current draw
        RoboRioSim.setVInVoltage(
                BatterySim.calculateDefaultBatteryLoadedVoltage(flywheelSim.getCurrentDraw()));
        // 6. Populate states using the exact same getters as the real robot
        super.updateInputs(inputs);
    }
}
