package first.robot.subsystems.elevator;

import first.robot.Constants;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.telemetry.Telemetry;

/**
 * Elevator subsystem (subsystem layer). Runs a trapezoid profile toward a goal height and sends
 * each step to the IO layer. Reads sensors only from {@link ElevatorIO.ElevatorIOStates}. Units:
 * meters, m/s.
 */
public class Elevator extends SubsystemBase {
    // atGoal() is true when the elevator is within 2 cm of its goal
    private static final double AT_GOAL_TOLERANCE_METERS = 0.02;

    private final ElevatorIO io;
    private final ElevatorIO.ElevatorIOStates states = new ElevatorIO.ElevatorIOStates();
    private final ElevatorVisual visual;
    private final double softLimitMinMeters;
    private final double softLimitMaxMeters;

    private final TrapezoidProfile profile;

    private TrapezoidProfile.State profileGoal = new TrapezoidProfile.State(0.0, 0.0);
    private TrapezoidProfile.State profileSetpoint = new TrapezoidProfile.State(0.0, 0.0);
    // Tracks who is currently in charge of the motor:
    // true -> periodic() steps TrapezoidProfile and sends position setpoints to the
    // SPARK MAX.
    // false -> periodic() leaves the motor alone so manual voltage, or
    // startup idle stays in control.
    private boolean closedLoopActive = false;

    public Elevator(ElevatorIO io, ElevatorConfig config) {
        this.io = io;
        this.softLimitMinMeters = config.softLimitMinMeters();
        this.softLimitMaxMeters = config.softLimitMaxMeters();
        this.visual = new ElevatorVisual("Elevator/Mechanism", config.maxHeightMeters());
        this.profile =
                new TrapezoidProfile(
                        new TrapezoidProfile.Constraints(
                                config.maxVelocityMetersPerSec(),
                                config.maxAccelerationMetersPerSecSq()));
    }

    @Override
    public void periodic() {
        // 1. Always read sensors, log telemetry, and update the visual—regardless of
        // control mode.
        io.updateStates(states);

        // While disabled the elevator can fall, so drop closed-loop control. The next goTo
        // command then restarts the profile from the measured height instead of jumping to the
        // old goal.
        if (RobotState.isDisabled()) {
            closedLoopActive = false;
            // Replace the SPARK's stored position setpoint. Without this, the SPARK drives
            // back to the old setpoint the moment the robot is re-enabled.
            io.setVoltage(0.0);
        }

        // 2. Only run the motion profile and send position setpoints when closed-loop
        // mode is active.
        if (closedLoopActive) {
            // Advance the smooth motion profile by 20 ms and send the intermediate setpoint
            // to PID
            profileSetpoint =
                    profile.calculate(Constants.LOOP_PERIOD_SECONDS, profileSetpoint, profileGoal);
            io.setPositionMeters(profileSetpoint.position);
        }

        Telemetry.log("Elevator/PositionMeters", states.positionMeters);
        Telemetry.log("Elevator/GoalMeters", profileGoal.position);
        Telemetry.log("Elevator/SetpointMeters", profileSetpoint.position);
        Telemetry.log("Elevator/VelocityMetersPerSec", states.velocityMetersPerSec);
        Telemetry.log("Elevator/SetpointVelocityMetersPerSec", profileSetpoint.velocity);
        Telemetry.log("Elevator/ClosedLoopActive", closedLoopActive);
        Telemetry.log("Elevator/AppliedVolts", states.appliedVolts);
        Telemetry.log("Elevator/CurrentAmps", states.currentAmps);
        visual.update(states.positionMeters, profileGoal.position, atGoal());
    }

    /**
     * Runs the elevator at a fixed voltage while held, then stops (pausing closed-loop control).
     */
    public Command runVoltageCommand(double volts) {
        return startEnd(
                () -> {
                    // Turn off closed-loop so periodic() doesn't overwrite our manual voltage 20 ms
                    // later.
                    closedLoopActive = false;
                    io.setVoltage(volts);
                },
                () -> {
                    // Keep closed-loop off when released so periodic() doesn't re-enable the motor.
                    closedLoopActive = false;
                    io.setVoltage(0.0);
                });
    }

    /** True when closed-loop control is on and the elevator is within tolerance of its goal. */
    public boolean atGoal() {
        return closedLoopActive
                && Math.abs(states.positionMeters - profileGoal.position)
                        <= AT_GOAL_TOLERANCE_METERS;
    }

    /**
     * Like {@link #goToHeightCommand}, but the command ENDS once the elevator reaches the target,
     * so it can be chained (for example "raise the elevator, then shoot"). The elevator keeps
     * holding the height after the command ends.
     */
    public Command goToHeightAndWaitCommand(double targetMeters) {
        return goToHeightCommand(targetMeters).andThen(Commands.waitUntil(this::atGoal));
    }

    /**
     * Smoothly moves the elevator to (and holds) a target height using TrapezoidProfile + onboard
     * PID. Ends immediately; use {@link #goToHeightAndWaitCommand} to wait for the elevator to
     * arrive.
     */
    public Command goToHeightCommand(double targetMeters) {
        return runOnce(
                () -> {
                    // If we were previously stopped or in manual voltage mode, sync the profile's
                    // starting state to where the elevator actually is right now so it doesn't
                    // jump.
                    if (!closedLoopActive) {
                        profileSetpoint =
                                new TrapezoidProfile.State(
                                        states.positionMeters, states.velocityMetersPerSec);
                    }
                    profileGoal =
                            new TrapezoidProfile.State(
                                    Math.clamp(
                                            targetMeters, softLimitMinMeters, softLimitMaxMeters),
                                    0.0);
                    closedLoopActive = true;
                });
    }
}
