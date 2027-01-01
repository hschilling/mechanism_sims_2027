package first.robot.subsystems.arm;

import org.wpilib.math.util.Units;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/** Mechanism2d drawing of the arm (visual, telemetry only). Takes the angle in radians. */
public class ArmVisual {
    private static final double AT_TARGET_TOLERANCE_DEG = 2.0;

    private static final Color8Bit COLOR_TOWER = new Color8Bit(Color.GRAY);
    private static final Color8Bit COLOR_MOVING = new Color8Bit(Color.DEEP_SKY_BLUE);
    private static final Color8Bit COLOR_AT_TARGET = new Color8Bit(Color.LIME_GREEN);
    private static final Color8Bit COLOR_TARGET = new Color8Bit(Color.YELLOW);

    private final String logKey;
    private final Mechanism2d mech = new Mechanism2d(2.0, 2.0);
    private final MechanismLigament2d armLigament;
    private final MechanismLigament2d targetLigament;

    public ArmVisual(String logKey, double armLengthMeters) {
        this.logKey = logKey;

        // Static support tower from floor up to pivot at (1.0, 0.8)
        MechanismRoot2d towerBase = mech.getRoot("ArmTower", 1.0, 0.0);
        towerBase.append(new MechanismLigament2d("Tower", 0.8, 90.0, 10.0, COLOR_TOWER));

        // Yellow "ghost" arm showing the target angle
        MechanismRoot2d targetPivot = mech.getRoot("TargetPivot", 1.0, 0.8);
        targetLigament =
                targetPivot.append(
                        new MechanismLigament2d(
                                "TargetArm", armLengthMeters, 0.0, 6.0, COLOR_TARGET));

        // Blue/Green actual arm pivoting from the same point
        MechanismRoot2d armPivot = mech.getRoot("ArmPivot", 1.0, 0.8);
        armLigament =
                armPivot.append(
                        new MechanismLigament2d(
                                "ActualArm", armLengthMeters, 0.0, 12.0, COLOR_MOVING));
    }

    public void update(double actualRadians, double targetRadians) {
        double actualDeg = Units.radiansToDegrees(actualRadians);
        double targetDeg = Units.radiansToDegrees(targetRadians);

        armLigament.setAngle(actualDeg);
        targetLigament.setAngle(targetDeg);

        boolean atTarget = Math.abs(actualDeg - targetDeg) <= AT_TARGET_TOLERANCE_DEG;
        if (atTarget) {
            armLigament.setColor(COLOR_AT_TARGET);
        } else {
            armLigament.setColor(COLOR_MOVING);
        }

        Telemetry.log(logKey, mech);
    }
}
