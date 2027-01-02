package first.robot.subsystems.arm;

import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.Constants.CanIds;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.SingleJointedArmSim;

/**
 * Per-robot values for the arm (config layer): motor, gearing, geometry, SPARK settings, and
 * profile limits. Use {@code alpha()} or {@code beta()}. Units: radians, meters, kg*m^2, volts.
 */
public record ArmConfig(
        CANPort canPort,
        int canId, // Leader motor CAN ID
        int followerCanId, // Second motor CAN ID, or CanIds.NO_FOLLOWER if there is only one motor
        boolean followerInverted, // true if the follower must spin OPPOSITE the leader
        DCMotor motor, // Motor type AND count: getNEO(1) with no follower, getNEO(2) with one
        double gearRatio, // Motor rotations per 1 arm rotation (e.g., 50.0 = 50:1)
        double armLengthMeters, // Pivot to tip length in meters
        double armMassKg, // Mass of the arm in kg
        double moiKgMetersSq, // Moment of Inertia (J) in kg*m^2
        double minAngleRadians, // Bottom hard stop (0.0 rad = horizontal)
        double maxAngleRadians, // Top hard stop (e.g., 120 deg)
        double softLimitMinRadians, // Lowest angle the motor is allowed to drive to
        double softLimitMaxRadians, // Highest angle the motor is allowed to drive to
        double maxVelocityRadPerSec, // Motion profile max speed
        double maxAccelerationRadPerSecSq, // Motion profile max acceleration
        double kCosVolts, // Gravity feedforward volts at horizontal (0 rad), see ArmIOSpark
        SparkMaxConfig sparkConfig) {
    /** Arm angle (radians) moved per 1 motor shaft rotation. */
    public double radiansPerMotorRotation() {
        return (2.0 * Math.PI) / gearRatio;
    }

    /** Motor shaft rotations required to rotate the arm by 1 radian. */
    public double motorRotationsPerRadian() {
        return 1.0 / radiansPerMotorRotation();
    }

    public static ArmConfig alpha() {
        double gearRatio = 50.0;
        double armLengthMeters = 0.6; // 60 cm (~24 inches)
        double armMassKg = 4.0; // 4 kg (~8.8 lb)
        double moi = SingleJointedArmSim.estimateMOI(armLengthMeters, armMassKg);

        SparkMaxConfig spark = new SparkMaxConfig();
        spark.inverted(false);
        spark.smartCurrentLimit(40);
        spark.idleMode(SparkBaseConfig.IdleMode.kBrake);

        spark.closedLoop.p(0.02);
        // Gravity feedforward is NOT set here (no kCos). ArmIOSpark computes it in Java from
        // kCosVolts below.

        // Stop motor output automatically within 5 degrees of the hard stops
        double motorRotPerRad = gearRatio / (2.0 * Math.PI);
        double softMin = Units.degreesToRadians(5.0);
        double softMax = Units.degreesToRadians(115.0);
        spark.softLimit.forwardSoftLimit(softMax * motorRotPerRad);
        spark.softLimit.forwardSoftLimitEnabled(true);
        spark.softLimit.reverseSoftLimit(softMin * motorRotPerRad);
        spark.softLimit.reverseSoftLimitEnabled(true);

        return new ArmConfig(
                CANPort.CAN_S0,
                CanIds.ARM_CAN_ID,
                CanIds.NO_FOLLOWER, // one motor, no follower
                false,
                DCMotor.getNEO(1), // 1 REV NEO motor
                gearRatio,
                armLengthMeters,
                armMassKg,
                moi,
                Units.degreesToRadians(0.0), // 0 deg = horizontal
                Units.degreesToRadians(120.0), // 120 deg = past vertical
                softMin,
                softMax,
                2.0, // max speed 2.0 rad/s (~115 deg/s)
                4.0, // max acceleration 4.0 rad/s^2
                1.09, // gravity feedforward volts at horizontal (0 deg)
                spark);
    }

    public static ArmConfig beta() {
        double gearRatio = 60.0;
        double armLengthMeters = 0.75;
        double armMassKg = 5.5;
        double moi = SingleJointedArmSim.estimateMOI(armLengthMeters, armMassKg);

        SparkMaxConfig spark = new SparkMaxConfig();
        spark.inverted(true);
        spark.smartCurrentLimit(40);
        spark.idleMode(SparkBaseConfig.IdleMode.kBrake);
        spark.closedLoop.p(0.15);
        // Gravity feedforward is NOT set here (no kCos), see kCosVolts below.

        // Stop motor output automatically within 5 degrees of the hard stops
        double motorRotPerRad = gearRatio / (2.0 * Math.PI);
        double softMin = Units.degreesToRadians(5.0);
        double softMax = Units.degreesToRadians(115.0);
        spark.softLimit.forwardSoftLimit(softMax * motorRotPerRad);
        spark.softLimit.forwardSoftLimitEnabled(true);
        spark.softLimit.reverseSoftLimit(softMin * motorRotPerRad);
        spark.softLimit.reverseSoftLimitEnabled(true);

        return new ArmConfig(
                CANPort.CAN_S0,
                CanIds.ARM_CAN_ID,
                CanIds.ARM_FOLLOWER_CAN_ID, // second NEO follows the first
                false, // TODO: set to match how the motors are mounted
                DCMotor.getNEO(2), // 2 NEOs!
                gearRatio,
                armLengthMeters,
                armMassKg,
                moi,
                Units.degreesToRadians(0.0),
                Units.degreesToRadians(120.0),
                softMin,
                softMax,
                2.0, // max speed 2.0 rad/s (~115 deg/s)
                4.0, // max acceleration 4.0 rad/s^2
                // 2 NEOs at 60:1 need less voltage per motor than 1 NEO at 50:1!
                0.78, // gravity feedforward volts at horizontal (0 deg)
                spark);
    }
}
