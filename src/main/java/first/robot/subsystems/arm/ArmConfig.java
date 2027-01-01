package first.robot.subsystems.arm;

import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.Constants.CanIDs;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.SingleJointedArmSim;

public record ArmConfig(
        CANPort canPort,
        int canId, // Leader motor CAN ID
        int followerCanId, // Second motor CAN ID, or CanIDs.NO_FOLLOWER if there is only one motor
        boolean followerInverted, // true if the follower must spin OPPOSITE the leader
        DCMotor motor, // Motor type AND count: getNEO(1) with no follower, getNEO(2) with one
        double gearRatio, // Motor rotations per 1 arm rotation (e.g., 50.0 = 50:1)
        double armLengthMeters, // Pivot to tip length in meters
        double armMassKg, // Mass of the arm in kg
        double moiKgMetersSq, // Moment of Inertia (J) in kg*m^2
        double minAngleRadians, // Bottom hard stop (0.0 rad = horizontal)
        double maxAngleRadians, // Top hard stop (e.g., 120 deg)
        double kGVolts, // Gravity feedforward voltage at horizontal (0 deg)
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

        spark.closedLoop.p(0.02);

        // Stop motor output automatically within 5 degrees of the hard stops
        double motorRotPerRad = gearRatio / (2.0 * Math.PI);
        spark.softLimit.forwardSoftLimit(Units.degreesToRadians(115.0) * motorRotPerRad);
        spark.softLimit.forwardSoftLimitEnabled(true);
        spark.softLimit.reverseSoftLimit(Units.degreesToRadians(5.0) * motorRotPerRad);
        spark.softLimit.reverseSoftLimitEnabled(true);

        return new ArmConfig(
                CANPort.CAN_S0,
                CanIDs.ARM_CANID,
                CanIDs.NO_FOLLOWER, // one motor, no follower
                false,
                DCMotor.getNEO(1), // 1 REV NEO motor
                gearRatio,
                armLengthMeters,
                armMassKg,
                moi,
                Units.degreesToRadians(0.0), // 0 deg = horizontal
                Units.degreesToRadians(120.0), // 120 deg = past vertical
                1.09, // Gravity feedforward voltage at horizontal (0 deg)
                spark);
    }

    public static ArmConfig beta() {
        double gearRatio = 60.0;
        double armLengthMeters = 0.75;
        double armMassKg = 5.5;
        double moi = SingleJointedArmSim.estimateMOI(armLengthMeters, armMassKg);
        double motorRotPerRad = gearRatio / (2.0 * Math.PI);

        SparkMaxConfig spark = new SparkMaxConfig();
        spark.inverted(true);
        spark.smartCurrentLimit(40);
        spark.closedLoop.p(0.15);
        spark.softLimit
                .forwardSoftLimit(Units.degreesToRadians(115.0) * motorRotPerRad)
                .forwardSoftLimitEnabled(true);
        spark.softLimit
                .reverseSoftLimit(Units.degreesToRadians(5.0) * motorRotPerRad)
                .reverseSoftLimitEnabled(true);

        return new ArmConfig(
                CANPort.CAN_S0,
                CanIDs.ARM_CANID,
                CanIDs.ARM_FOLLOWER_CANID, // second NEO follows the first
                false, // TODO: set to match how the motors are mounted
                DCMotor.getNEO(2), // 2 NEOs!
                gearRatio,
                armLengthMeters,
                armMassKg,
                moi,
                Units.degreesToRadians(0.0),
                Units.degreesToRadians(120.0),
                0.78, // 2 NEOs at 60:1 need less voltage per motor than 1 NEO at 50:1!
                spark);
    }
}
