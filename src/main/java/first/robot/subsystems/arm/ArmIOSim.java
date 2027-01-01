package first.robot.subsystems.arm;

import com.revrobotics.sim.SparkMaxSim;
import first.robot.Constants;
import first.robot.util.SimBattery;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;

/**
 * Simulated arm IO (sim layer). Extends {@link ArmIOSpark} so the real SPARK configuration runs in
 * sim, wrapped in REV's {@code SparkMaxSim} and driven by a {@code SingleJointedArmSim}. Units:
 * radians, rad/s, volts, amps.
 */
public class ArmIOSim extends ArmIOSpark {
    private final SparkMaxSim sparkSim;
    private final SingleJointedArmSim armSim;

    public ArmIOSim(ArmConfig config) {
        super(config); // Applies Alpha/Beta's exact SparkMaxConfig!

        sparkSim = new SparkMaxSim(motor, config.motor());
        // The reset inside super() ran before sparkSim existed, so repeat it now.
        resetPosition(config.minAngleRadians());

        armSim =
                new SingleJointedArmSim(
                        config.motor(),
                        config.gearRatio(),
                        config.moiKgMetersSq(),
                        config.armLengthMeters(),
                        config.minAngleRadians(),
                        config.maxAngleRadians(),
                        true, // Simulate gravity!
                        config.minAngleRadians() // Starting angle (0.0 rad = horizontal)
                        );
    }

    /**
     * Resets the arm angle. REV's SPARK simulator keeps its OWN position and copies it onto the
     * encoder every time iterate() runs, so resetting only the encoder (what the real code does)
     * gets undone on the next loop. Reset the simulator's position too.
     */
    @Override
    public void resetPosition(double positionRadians) {
        super.resetPosition(positionRadians);
        // sparkSim is null when this is called from the parent constructor, before this class
        // has finished building.
        if (sparkSim != null) {
            sparkSim.setPosition(positionRadians * config.motorRotationsPerRadian());
        }
    }

    @Override
    public void updateStates(ArmIOStates states) {
        // 1. Read simulated battery voltage
        double busVoltage = RobotController.getBatteryVoltage();

        // 2. Feed SPARK MAX output voltage into the arm physics model
        //    Save the duty cycle now: iterate() below changes it for the next loop.
        double dutyCycle = sparkSim.getAppliedOutput(); // -1 to 1
        double appliedVolts = dutyCycle * busVoltage;
        armSim.setInputVoltage(appliedVolts);

        // 3. Step physics forward by 20 ms
        armSim.update(Constants.LOOP_PERIOD_SECONDS);

        // 4. Convert angular velocity (rad/s) -> native motor shaft RPM for SparkMaxSim
        double motorRpm = armSim.getVelocity() * config.motorRotationsPerRadian() * 60.0;
        sparkSim.iterate(motorRpm, busVoltage, Constants.LOOP_PERIOD_SECONDS);

        // 5. Add the arm's battery current to the battery total. Robot.simulationPeriodic()
        //    sags the battery once per loop using the sum of ALL mechanisms and the drive.
        //    SimBattery turns motor current into battery current with the duty cycle.
        SimBattery.addMotorCurrent(armSim.getCurrentDraw(), dutyCycle);

        // 6. Populate states using the exact same getters & conversions as the real robot
        super.updateStates(states);
    }
}
