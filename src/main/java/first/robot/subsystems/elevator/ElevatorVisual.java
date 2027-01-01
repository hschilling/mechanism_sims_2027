package first.robot.subsystems.elevator;

import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/** Mechanism2d drawing of the elevator (visual, telemetry only). Takes the height in meters. */
public class ElevatorVisual {
    private static final double AT_TARGET_TOLERANCE_METERS = 0.02; // 2 cm

    private static final Color8Bit COLOR_MAST = new Color8Bit(Color.GRAY);
    private static final Color8Bit COLOR_MOVING = new Color8Bit(Color.DEEP_SKY_BLUE);
    private static final Color8Bit COLOR_AT_TARGET = new Color8Bit(Color.LIME_GREEN);
    private static final Color8Bit COLOR_TARGET = new Color8Bit(Color.YELLOW);

    private final String logKey;
    private final Mechanism2d mech = new Mechanism2d(2.0, 2.0);
    private final MechanismLigament2d carriage;
    private final MechanismLigament2d targetBar;

    public ElevatorVisual(String logKey, double maxHeightMeters) {
        this.logKey = logKey;

        // Static gray mast showing the full travel range (0.0 m to maxHeightMeters)
        MechanismRoot2d mastRoot = mech.getRoot("ElevatorMast", 0.8, 0.2);
        mastRoot.append(new MechanismLigament2d("Mast", maxHeightMeters, 90.0, 6.0, COLOR_MAST));

        // Moving elevator carriage (grows upward from 0.2)
        MechanismRoot2d carriageRoot = mech.getRoot("ElevatorCarriage", 0.8, 0.2);
        carriage =
                carriageRoot.append(
                        new MechanismLigament2d("Carriage", 0.0, 90.0, 20.0, COLOR_MOVING));

        // Yellow Target Height bar right next to the carriage
        MechanismRoot2d targetRoot = mech.getRoot("ElevatorTarget", 1.2, 0.2);
        targetBar =
                targetRoot.append(
                        new MechanismLigament2d("TargetHeight", 0.0, 90.0, 14.0, COLOR_TARGET));
    }

    public void update(double actualMeters, double targetMeters) {
        carriage.setLength(actualMeters);
        targetBar.setLength(targetMeters);

        boolean atTarget = Math.abs(actualMeters - targetMeters) <= AT_TARGET_TOLERANCE_METERS;
        if (atTarget) {
            carriage.setColor(COLOR_AT_TARGET);
        } else {
            carriage.setColor(COLOR_MOVING);
        }

        Telemetry.log(logKey, mech);
    }
}
