
package first.robot.subsystems.flywheel;

import com.revrobotics.sim.SparkMaxSim;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.math.system.Models;
import first.robot.Constants;
import first.robot.util.SimBattery;

import org.wpilib.math.util.Units;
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
    public void updateStates(FlywheelIOStates states) {
        // 1. Read the current simulated battery voltage
        double busVoltage = RobotController.getBatteryVoltage();

        // 2. Feed what the SPARK MAX is outputting into the flywheel physics model
        //    Save the duty cycle now: iterate() below changes it for the next loop.
        double dutyCycle = sparkSim.getAppliedOutput(); // -1 to 1
        double appliedVolts = dutyCycle * busVoltage;
        flywheelSim.setInputVoltage(appliedVolts);

        // 3. Step the physics forward by one 20 ms robot loop
        flywheelSim.update(Constants.LOOP_PERIOD_SECONDS);

        // 4. Convert flywheel rad/s -> motor shaft RPM and tick the simulated SPARK MAX
        double flywheelRpm = Units.radiansPerSecondToRotationsPerMinute(
                flywheelSim.getAngularVelocity());
        double motorRpm = flywheelRpm * this.gearRatio;
        sparkSim.iterate(motorRpm, busVoltage, Constants.LOOP_PERIOD_SECONDS);

        // 5. Add the flywheel's battery current to the battery total. Robot.simulationPeriodic()
        //    sags the battery once per loop using the sum of ALL mechanisms and the drive.
        //    SimBattery turns motor current into battery current with the duty cycle.
        SimBattery.addMotorCurrent(flywheelSim.getCurrentDraw(), dutyCycle);

        // 6. Populate states using the exact same getters as the real robot
        super.updateStates(states);
    }
}
