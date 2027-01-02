package first.robot.subsystems.arm;

import first.robot.Constants;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.Units;
import org.wpilib.telemetry.Telemetry;

/**
 * Arm subsystem (subsystem layer). Runs a trapezoid profile toward a goal angle and sends each step
 * to the IO layer. Reads sensors only from {@link ArmIO.ArmIOStates}. Works in radians and rad/s;
 * telemetry is logged in degrees.
 */
public class Arm extends SubsystemBase {
    // atGoal() is true when the arm is within 2 degrees of its goal
    private static final double AT_GOAL_TOLERANCE_RADIANS = Units.degreesToRadians(2.0);

    private final ArmIO io;
    private final ArmIO.ArmIOStates states = new ArmIO.ArmIOStates();
    private final ArmVisual visual;
    private final double softLimitMinRadians;
    private final double softLimitMaxRadians;
    private final TrapezoidProfile profile;

    private TrapezoidProfile.State profileGoal = new TrapezoidProfile.State(0.0, 0.0);
    private TrapezoidProfile.State profileSetpoint = new TrapezoidProfile.State(0.0, 0.0);

    // Tracks who is currently in charge of the motor:
    // true -> periodic() steps TrapezoidProfile and sends position + cosine FF to
    // the SPARK MAX.
    // false -> periodic() leaves the motor alone so manual voltage or startup idle
    // stays in control.
    private boolean closedLoopActive = false;

    public Arm(ArmIO io, ArmConfig config) {
        this.io = io;
        this.softLimitMinRadians = config.softLimitMinRadians();
        this.softLimitMaxRadians = config.softLimitMaxRadians();
        this.visual = new ArmVisual("Arm/Mechanism", config.armLengthMeters());
        this.profile =
                new TrapezoidProfile(
                        new TrapezoidProfile.Constraints(
                                config.maxVelocityRadPerSec(),
                                config.maxAccelerationRadPerSecSq()));
    }

    @Override
    public void periodic() {
        io.updateStates(states);

        // While disabled the arm can fall, so drop closed-loop control. The next goTo command
        // then restarts the profile from the measured angle instead of jumping to the old goal.
        if (RobotState.isDisabled()) {
            closedLoopActive = false;
            // Replace the SPARK's stored position setpoint. Without this, the SPARK drives
            // back to the old setpoint the moment the robot is re-enabled.
            io.setVoltage(0.0);
        }

        if (closedLoopActive) {
            profileSetpoint =
                    profile.calculate(Constants.LOOP_PERIOD_SECONDS, profileSetpoint, profileGoal);
            io.setPositionRadians(profileSetpoint.position);
        }

        Telemetry.log("Arm/PositionDegrees", Units.radiansToDegrees(states.positionRadians));
        Telemetry.log("Arm/GoalDegrees", Units.radiansToDegrees(profileGoal.position));
        Telemetry.log("Arm/SetpointDegrees", Units.radiansToDegrees(profileSetpoint.position));
        Telemetry.log(
                "Arm/VelocityDegreesPerSec", Units.radiansToDegrees(states.velocityRadPerSec));
        Telemetry.log(
                "Arm/SetpointVelocityDegreesPerSec",
                Units.radiansToDegrees(profileSetpoint.velocity));
        Telemetry.log("Arm/ClosedLoopActive", closedLoopActive);
        Telemetry.log("Arm/AppliedVolts", states.appliedVolts);
        Telemetry.log("Arm/CurrentAmps", states.currentAmps);

        visual.update(states.positionRadians, profileGoal.position, atGoal());
    }

    /** Runs the arm at a fixed voltage while held, then stops (pausing closed-loop control). */
    public Command runVoltageCommand(double volts) {
        return startEnd(
                () -> {
                    closedLoopActive = false;
                    io.setVoltage(volts);
                },
                () -> {
                    closedLoopActive = false;
                    io.setVoltage(0.0);
                });
    }

    /** True when closed-loop control is on and the arm is within tolerance of its goal angle. */
    public boolean atGoal() {
        return closedLoopActive
                && Math.abs(states.positionRadians - profileGoal.position)
                        <= AT_GOAL_TOLERANCE_RADIANS;
    }

    /**
     * Like {@link #goToAngleCommand}, but the command ENDS once the arm reaches the target, so it
     * can be chained (for example "raise the arm, then shoot"). The arm keeps holding the angle
     * after the command ends.
     */
    public Command goToAngleAndWaitCommand(double targetRadians) {
        return goToAngleCommand(targetRadians).andThen(Commands.waitUntil(this::atGoal));
    }

    /**
     * Smoothly moves the arm to (and holds) a target angle using TrapezoidProfile + onboard PID.
     * Ends immediately; use {@link #goToAngleAndWaitCommand} to wait for the arm to arrive.
     */
    public Command goToAngleCommand(double targetRadians) {
        return runOnce(
                () -> {
                    if (!closedLoopActive) {
                        profileSetpoint =
                                new TrapezoidProfile.State(
                                        states.positionRadians, states.velocityRadPerSec);
                    }
                    profileGoal =
                            new TrapezoidProfile.State(
                                    Math.clamp(
                                            targetRadians,
                                            softLimitMinRadians,
                                            softLimitMaxRadians),
                                    0.0);
                    closedLoopActive = true;
                });
    }
}
