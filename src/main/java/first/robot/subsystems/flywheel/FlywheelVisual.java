package first.robot.subsystems.flywheel;

import first.robot.Constants;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/** Mechanism2d drawing of the flywheel (visual, telemetry only). Takes the speed in RPM. */
public class FlywheelVisual {
    private static final double MAX_DISPLAY_RPM = 6000.0;
    private static final double MAX_BAR_HEIGHT = 2.4;
    static final double AT_SPEED_TOLERANCE_RPM = 50.0;

    private static final Color8Bit COLOR_TARGET = new Color8Bit(Color.YELLOW);
    private static final Color8Bit COLOR_RAMPING = new Color8Bit(Color.DEEP_SKY_BLUE);
    private static final Color8Bit COLOR_AT_SPEED = new Color8Bit(Color.LIME_GREEN);

    private final String logKey;
    private final Mechanism2d mech = new Mechanism2d(4.0, 3.0);
    private final MechanismLigament2d wheelSpoke;
    private final MechanismLigament2d targetBar;
    private final MechanismLigament2d actualBar;

    private double wheelAngleDeg = 0.0;

    public FlywheelVisual(String logKey) {
        this.logKey = logKey;

        // Left side: Spinning flywheel spoke
        MechanismRoot2d wheelRoot = mech.getRoot("WheelCenter", 1.2, 1.5);
        wheelSpoke =
                wheelRoot.append(
                        new MechanismLigament2d(
                                "Spoke", 0.8, 0.0, 8.0, new Color8Bit(Color.WHITE)));

        // Right side: Target vs. Actual bar plot
        MechanismRoot2d targetRoot = mech.getRoot("TargetBarRoot", 2.7, 0.3);
        targetBar =
                targetRoot.append(
                        new MechanismLigament2d("TargetRPM", 0.0, 90.0, 24.0, COLOR_TARGET));

        MechanismRoot2d actualRoot = mech.getRoot("ActualBarRoot", 3.3, 0.3);
        actualBar =
                actualRoot.append(
                        new MechanismLigament2d("ActualRPM", 0.0, 90.0, 24.0, COLOR_RAMPING));
    }

    public void update(double actualRpm, double targetRpm) {
        // Update spinning spoke angle (RPM -> deg/sec -> deg per 20 ms loop)
        double degPerSec = actualRpm * 6.0;
        wheelAngleDeg = (wheelAngleDeg + degPerSec * Constants.LOOP_PERIOD_SECONDS) % 360.0;
        wheelSpoke.setAngle(wheelAngleDeg);

        // Update bar heights
        targetBar.setLength(rpmToBarHeight(targetRpm));
        actualBar.setLength(rpmToBarHeight(actualRpm));

        // Highlight Actual bar green when up to speed
        boolean atSpeed =
                targetRpm > 0.0 && Math.abs(actualRpm - targetRpm) <= AT_SPEED_TOLERANCE_RPM;
        if (atSpeed) {
            actualBar.setColor(COLOR_AT_SPEED);
        } else {
            actualBar.setColor(COLOR_RAMPING);
        }

        Telemetry.log(logKey, mech);
    }

    private double rpmToBarHeight(double rpm) {
        double normalized = Math.max(0.0, Math.min(rpm / MAX_DISPLAY_RPM, 1.0));
        return normalized * MAX_BAR_HEIGHT;
    }
}
