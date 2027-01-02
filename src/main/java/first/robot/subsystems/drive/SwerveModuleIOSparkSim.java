package first.robot.subsystems.drive;

import com.revrobotics.sim.SparkFlexSim;
import com.revrobotics.sim.SparkMaxSim;
import first.robot.Constants;
import first.robot.Constants.SwerveSimConstants;
import first.robot.util.SimBattery;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.RobotController;

/**
 * Simulation of one MAXSwerve module that runs the REAL robot code.
 *
 * <p>This class extends {@link SwerveModuleIOSpark}, so the real SPARK objects are created and
 * configured exactly as on the robot (same PID gains, feedforward, current limits, position
 * wrapping). REV's SPARK simulator ({@link SparkFlexSim}, {@link SparkMaxSim}) then runs those
 * SPARKs' closed loops, and WPILib {@link DCMotorSim} physics supplies the motion. Readings go back
 * through the real {@code updateStates()} and unit conversions. This is the same pattern as
 * ArmIOSim, ElevatorIOSim, and FlywheelIOSim.
 *
 * <p>The alternative is {@link SwerveModuleIOWpilibSim}, which does not use REV's simulator and has
 * its own sim-only gains. Pick one with {@code SwerveSimConstants.USE_REV_SPARK_SIM}.
 *
 * <h2>Each loop</h2>
 *
 * <ol>
 *   <li>Read what each SPARK is outputting (duty cycle, -1 to 1) and turn it into volts.
 *   <li>Step the physics with those volts.
 *   <li>Tell each SPARK sim how fast its feedback sensor is now turning, with {@code iterate()}.
 *       The SPARK sim uses this to run its closed loop and to update the encoder that the real code
 *       reads.
 *   <li>Call the real {@code updateStates()}.
 * </ol>
 *
 * <h2>Units passed to iterate()</h2>
 *
 * {@code SparkSim.iterate(velocity, ...)} expects the speed of the SPARK's SELECTED FEEDBACK
 * SENSOR, in RPM:
 *
 * <ul>
 *   <li>Drive SPARK: feedback is the motor's built-in encoder, so pass MOTOR RPM.
 *   <li>Turn SPARK: feedback is the absolute encoder on the module output (see SwerveModuleConfig),
 *       so pass MODULE RPM, not motor RPM.
 * </ul>
 *
 * DCMotorSim reports OUTPUT-shaft rad/s (wheel or module), so the drive speed is multiplied by the
 * drive gear reduction to get motor RPM.
 */
public class SwerveModuleIOSparkSim extends SwerveModuleIOSpark {
    private final SparkFlexSim driveSparkSim;
    private final SparkMaxSim turnSparkSim;
    private final DCMotorSim driveSim;
    private final DCMotorSim turnSim;
    private final double driveReduction;
    private final double driveMetersPerMotorRotation;

    public SwerveModuleIOSparkSim(SwerveModuleConfig config) {
        super(config); // creates and configures the real SPARKs

        DCMotor driveMotor = config.driveMotor();
        DCMotor turnMotor = config.turnMotor();
        driveReduction = config.driveReduction();
        driveMetersPerMotorRotation = config.driveMetersPerMotorRotation();

        // Drive SPARK sim. Its iterate() gets motor RPM, so the plain motor model
        // is right for its current calculation.
        driveSparkSim = new SparkFlexSim(driveSpark, driveMotor);

        // Turn SPARK sim. Its iterate() gets MODULE RPM (see class comment). The
        // SPARK sim also uses that speed to estimate motor current, so give it the
        // motor "with the gearbox included": withReduction() makes a module-speed
        // input give the right current. Without this, the sim would think the
        // motor is nearly stalled and the 20 A current limit would cut in.
        turnSparkSim =
                new SparkMaxSim(
                        turnSpark,
                        turnMotor.withReduction(SwerveSimConstants.TURN_MOTOR_REDUCTION));

        // Physics. Arguments: motor, moment of inertia (kg*m^2), gear reduction
        // (motor turns per output turn). Same physics as SwerveModuleIOWpilibSim.
        // Note: the 2027 Models class has no "wheel" factory. A DCMotorSim needs this two-state
        // (position + velocity) model, and the single-jointed-arm one is the right fit for a wheel
        // too.
        driveSim =
                new DCMotorSim(
                        Models.singleJointedArmFromPhysicalConstants(
                                driveMotor,
                                SwerveSimConstants.DRIVE_MOMENT_OF_INERTIA_KG_METERS_SQ,
                                driveReduction),
                        driveMotor);
        turnSim =
                new DCMotorSim(
                        Models.singleJointedArmFromPhysicalConstants(
                                turnMotor,
                                SwerveSimConstants.TURN_MOMENT_OF_INERTIA_KG_METERS_SQ,
                                SwerveSimConstants.TURN_MOTOR_REDUCTION),
                        turnMotor);

        // Start the drive distance at 0 m (the parent constructor's zeroing ran before
        // driveSparkSim existed, so zero the sim here too).
        resetDrivePosition(0.0);
    }

    @Override
    public void updateStates(SwerveModuleIOStates states) {
        double busVoltage = RobotController.getBatteryVoltage(); // volts
        double dt = Constants.LOOP_PERIOD_SECONDS; // seconds

        // Drive: SPARK applied output (-1 to 1) * bus volts = volts into physics.
        // Save the duty cycle now: iterate() below changes it for the next loop.
        double driveDutyCycle = driveSparkSim.getAppliedOutput();
        driveSim.setInputVoltage(driveDutyCycle * busVoltage);
        driveSim.update(dt);
        // wheel rad/s -> wheel RPM -> MOTOR RPM (drive feedback is on the motor)
        double wheelRpm = Units.radiansPerSecondToRotationsPerMinute(driveSim.getAngularVelocity());
        double driveMotorRpm = wheelRpm * driveReduction;
        driveSparkSim.iterate(driveMotorRpm, busVoltage, dt);

        // Turn: same steps
        double turnDutyCycle = turnSparkSim.getAppliedOutput();
        turnSim.setInputVoltage(turnDutyCycle * busVoltage);
        turnSim.update(dt);
        // module rad/s -> MODULE RPM (turn feedback is the absolute encoder on the
        // module output)
        double moduleRpm = Units.radiansPerSecondToRotationsPerMinute(turnSim.getAngularVelocity());
        turnSparkSim.iterate(moduleRpm, busVoltage, dt);

        // Add both motors' battery current to the battery total.
        // Robot.simulationPeriodic() sags the battery once per loop using the sum of
        // ALL mechanisms and the drive. SimBattery turns motor current into battery
        // current with the duty cycle.
        SimBattery.addMotorCurrent(driveSim.getCurrentDraw(), driveDutyCycle);
        SimBattery.addMotorCurrent(turnSim.getCurrentDraw(), turnDutyCycle);

        // Read everything back through the real code and unit conversions
        super.updateStates(states);
    }

    /**
     * Resets the drive distance. REV's SPARK simulator keeps its OWN position and copies it onto
     * the encoder every time iterate() runs, so resetting only the encoder (what the real code
     * does) gets undone on the next loop. Reset the simulator's position too.
     */
    @Override
    public void resetDrivePosition(double positionMeters) {
        super.resetDrivePosition(positionMeters);
        // driveSparkSim is null if this is ever called from the parent
        // constructor, before this class has finished building.
        if (driveSparkSim != null) {
            // meters / (meters per motor rotation) = motor rotations, which is what
            // SparkSim.setPosition expects
            driveSparkSim.setPosition(positionMeters / driveMetersPerMotorRotation);
        }
    }
}
