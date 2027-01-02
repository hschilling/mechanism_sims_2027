package first.robot.subsystems.flywheel;

import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.Constants.CanIds;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;

/**
 * Per-robot values for the flywheel (config layer): motor, gearing, inertia, and SPARK settings.
 * Use {@code alpha()} or {@code beta()}. Units: kg*m^2, volts.
 */
public record FlywheelConfig(
        CANPort canPort, // SystemCore onboard CAN port (e.g., CANPort.CAN_S0)
        int canId, // Leader motor CAN ID
        int followerCanId, // Second motor CAN ID, or CanIds.NO_FOLLOWER if there is only one motor
        boolean followerInverted, // true if the follower must spin OPPOSITE the leader
        DCMotor motor, // Motor type AND count: getNEO(1) with no follower, getNEO(2) with one
        double gearRatio, // Motor rotations per 1 flywheel rotation
        double moiKgMetersSq, // Moment of Inertia (J) from CAD (how "heavy" it is to spin up)
        SparkMaxConfig sparkConfig) {
    public static FlywheelConfig alpha() {
        SparkMaxConfig spark = new SparkMaxConfig();
        spark.inverted(false);
        spark.smartCurrentLimit(40);
        spark.idleMode(SparkBaseConfig.IdleMode.kCoast);

        // Add closed-loop velocity gains to the SparkMaxConfig
        spark.closedLoop.feedForward.kV(12.0 / 5676.0);
        // A small P fixes what kV alone misses. In sim, kV alone settles about 1.7% fast
        // (3052 RPM for 3000), because the sim flywheel has no friction.
        spark.closedLoop.p(0.0002);

        return new FlywheelConfig(
                CANPort.CAN_S0, // SystemCore CAN Bus 0
                CanIds.FLYWHEEL_CAN_ID, // CAN ID
                CanIds.NO_FOLLOWER, // one motor, no follower
                false,
                DCMotor.getNEO(1), // 1 REV NEO motor
                1.0, // 1:1 gear ratio
                0.004, // Typical single-wheel shooter MOI (kg*m^2)
                spark);
    }

    public static FlywheelConfig beta() {
        SparkMaxConfig spark = new SparkMaxConfig();
        spark.inverted(true);
        spark.smartCurrentLimit(40);
        spark.idleMode(SparkBaseConfig.IdleMode.kCoast);
        spark.closedLoop.feedForward.kV(12.0 / 5676.0);
        spark.closedLoop.p(0.0001);

        return new FlywheelConfig(
                CANPort.CAN_S0,
                CanIds.FLYWHEEL_CAN_ID,
                CanIds.FLYWHEEL_FOLLOWER_CAN_ID, // second NEO follows the first
                false, // TODO: set to match how the motors are mounted
                DCMotor.getNEO(2), // Upgraded to 2 NEOs!
                1.0,
                0.006, // Slightly heavier flywheel
                spark);
    }
}
