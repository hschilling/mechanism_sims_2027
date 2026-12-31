
package first.robot.subsystems.flywheel;

import com.revrobotics.spark.config.SparkMaxConfig;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;

public record FlywheelConfig(
    CANPort canPort,         // SystemCore onboard CAN port (e.g., CANPort.CAN_S0)
    int canId,
    DCMotor motor,
    double gearRatio,        // Motor rotations per 1 flywheel rotation (1.0 = direct drive, 0.5 = 2:1 speed up)
    double moiKgMetersSq,    // Moment of Inertia (J) from CAD (how "heavy" it is to spin up)
    SparkMaxConfig sparkConfig
) {
    public static FlywheelConfig alpha() {
        SparkMaxConfig spark = new SparkMaxConfig();
        spark.inverted(false);
        spark.smartCurrentLimit(40);

        return new FlywheelConfig(
            CANPort.CAN_S0,     // SystemCore CAN Bus 0
            20,                 // CAN ID
            DCMotor.getNEO(1),  // 1 REV NEO motor
            1.0,                // 1:1 gear ratio
            0.004,              // Typical single-wheel shooter MOI (kg*m^2)
            spark
        );
    }
}

