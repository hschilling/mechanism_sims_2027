
package first.robot.subsystems.elevator;

import com.revrobotics.spark.config.SparkMaxConfig;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

import first.robot.Constants.CanIDs;

public record ElevatorConfig(
        CANPort canPort,
        int canId,
        DCMotor motor,
        double gearRatio, // Motor rotations per 1 drum rotation (e.g., 10.0 = 10:1 reduction)
        double carriageMassKg, // Weight of the moving carriage/stages in kg
        double drumRadiusMeters, // Radius of the sprocket/pulley winding the chain/rope
        double minHeightMeters, // Bottom hard stop (usually 0.0 m)
        double maxHeightMeters, // Top hard stop (e.g., 1.5 m)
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

        spark.closedLoop.p(0.4); // this worked the best to have the velocity profiles match. Could do a little
                                 // more but this is good
        spark.closedLoop.feedForward.kG(0.57);

        // Stop motor output automatically if we get within 5 cm of the hard stops
        double motorRotPerMeter = gearRatio / (2.0 * Math.PI * drumRadiusMeters);
        spark.softLimit.forwardSoftLimit(1.45 * motorRotPerMeter);
        spark.softLimit.forwardSoftLimitEnabled(true);
        spark.softLimit.reverseSoftLimit(0.05 * motorRotPerMeter);
        spark.softLimit.reverseSoftLimitEnabled(true);

        return new ElevatorConfig(
                CANPort.CAN_S0,
                CanIDs.ELEVATOR_CANID,
                DCMotor.getNEO(1), // 1 REV NEO motor
                gearRatio,
                5.0, // 5 kg (~11 lb) carriage
                drumRadiusMeters,
                0.0, // Bottom: 0.0 m
                1.5, // Top: 1.5 m
                spark);
    }


   public static ElevatorConfig beta() {
        double gearRatio = 12.0;
        double drumRadiusMeters = Units.inchesToMeters(1.0);
        double motorRotPerMeter = gearRatio / (2.0 * Math.PI * drumRadiusMeters);

        SparkMaxConfig spark = new SparkMaxConfig();
        spark.inverted(true);
        spark.smartCurrentLimit(40);
        spark.closedLoop.p(0.04);
        spark.closedLoop.feedForward.kG(0.30);
        spark.softLimit.forwardSoftLimit(1.75 * motorRotPerMeter).forwardSoftLimitEnabled(true);
        spark.softLimit.reverseSoftLimit(0.05 * motorRotPerMeter).reverseSoftLimitEnabled(true);

        return new ElevatorConfig(
            CANPort.CAN_S0,
            CanIDs.ELEVATOR_CANID,
            DCMotor.getNEO(2),  // Upgraded to 2 NEOs!
            gearRatio,
            7.0,                // Heavier 7 kg carriage
            drumRadiusMeters,
            0.0,
            1.8,                // Taller 1.8 m mast
            spark
        );
    }


}
