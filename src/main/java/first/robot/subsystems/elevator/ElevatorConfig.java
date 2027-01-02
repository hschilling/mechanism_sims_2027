package first.robot.subsystems.elevator;

import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.Constants.CanIds;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

/**
 * Per-robot values for the elevator (config layer): motor, gearing, geometry, SPARK settings, and
 * profile limits. Use {@code alpha()} or {@code beta()}. Units: meters, kg, volts.
 */
public record ElevatorConfig(
        CANPort canPort,
        int canId, // Leader motor CAN ID
        int followerCanId, // Second motor CAN ID, or CanIds.NO_FOLLOWER if there is only one motor
        boolean followerInverted, // true if the follower must spin OPPOSITE the leader
        DCMotor motor, // Motor type AND count: getNEO(1) with no follower, getNEO(2) with one
        double gearRatio, // Motor rotations per 1 drum rotation (e.g., 10.0 = 10:1 reduction)
        double carriageMassKg, // Weight of the moving carriage/stages in kg
        double drumRadiusMeters, // Radius of the sprocket/pulley winding the chain/rope
        double minHeightMeters, // Bottom hard stop (usually 0.0 m)
        double maxHeightMeters, // Top hard stop (e.g., 1.5 m)
        double softLimitMinMeters, // Lowest height the motor is allowed to drive to
        double softLimitMaxMeters, // Highest height the motor is allowed to drive to
        double maxVelocityMetersPerSec, // Motion profile max speed
        double maxAccelerationMetersPerSecSq, // Motion profile max acceleration
        SparkMaxConfig sparkConfig) {
    /** Linear distance (meters) the elevator moves per 1 motor shaft rotation. */
    public double metersPerMotorRotation() {
        return (2.0 * Math.PI * drumRadiusMeters) / gearRatio;
    }

    /** Motor shaft rotations required to move the elevator 1 meter. */
    public double motorRotationsPerMeter() {
        return 1.0 / metersPerMotorRotation();
    }

    public static ElevatorConfig alpha() {
        double gearRatio = 10.0;
        double drumRadiusMeters = Units.inchesToMeters(1.0); // 2-inch diameter sprocket/drum

        SparkMaxConfig spark = new SparkMaxConfig();
        spark.inverted(false);
        spark.smartCurrentLimit(40);
        spark.idleMode(SparkBaseConfig.IdleMode.kBrake);

        // P = 0.4 made the measured velocity follow the profile well in sim.
        spark.closedLoop.p(0.4);
        spark.closedLoop.feedForward.kG(0.57);

        // Stop motor output automatically if we get within 5 cm of the hard stops
        double motorRotPerMeter = gearRatio / (2.0 * Math.PI * drumRadiusMeters);
        double softMin = 0.05;
        double softMax = 1.45;
        spark.softLimit.forwardSoftLimit(softMax * motorRotPerMeter);
        spark.softLimit.forwardSoftLimitEnabled(true);
        spark.softLimit.reverseSoftLimit(softMin * motorRotPerMeter);
        spark.softLimit.reverseSoftLimitEnabled(true);

        return new ElevatorConfig(
                CANPort.CAN_S0,
                CanIds.ELEVATOR_CAN_ID,
                CanIds.NO_FOLLOWER, // one motor, no follower
                false,
                DCMotor.getNEO(1), // 1 REV NEO motor
                gearRatio,
                5.0, // 5 kg (~11 lb) carriage
                drumRadiusMeters,
                0.0, // Bottom: 0.0 m
                1.5, // Top: 1.5 m
                softMin,
                softMax,
                1.0, // max speed 1.0 m/s
                2.0, // max acceleration 2.0 m/s^2
                spark);
    }

    public static ElevatorConfig beta() {
        double gearRatio = 12.0;
        double drumRadiusMeters = Units.inchesToMeters(1.0);

        SparkMaxConfig spark = new SparkMaxConfig();
        spark.inverted(true);
        spark.smartCurrentLimit(40);
        spark.idleMode(SparkBaseConfig.IdleMode.kBrake);
        spark.closedLoop.p(0.04);
        spark.closedLoop.feedForward.kG(0.30);

        // Stop motor output automatically if we get within 5 cm of the hard stops
        double motorRotPerMeter = gearRatio / (2.0 * Math.PI * drumRadiusMeters);
        double softMin = 0.05;
        double softMax = 1.75;
        spark.softLimit.forwardSoftLimit(softMax * motorRotPerMeter);
        spark.softLimit.forwardSoftLimitEnabled(true);
        spark.softLimit.reverseSoftLimit(softMin * motorRotPerMeter);
        spark.softLimit.reverseSoftLimitEnabled(true);

        return new ElevatorConfig(
                CANPort.CAN_S0,
                CanIds.ELEVATOR_CAN_ID,
                CanIds.ELEVATOR_FOLLOWER_CAN_ID, // second NEO follows the first
                false, // TODO: set to match how the motors are mounted
                DCMotor.getNEO(2), // Upgraded to 2 NEOs!
                gearRatio,
                7.0, // Heavier 7 kg carriage
                drumRadiusMeters,
                0.0,
                1.8, // Taller 1.8 m mast
                softMin,
                softMax,
                1.0, // max speed 1.0 m/s
                2.0, // max acceleration 2.0 m/s^2
                spark);
    }
}
