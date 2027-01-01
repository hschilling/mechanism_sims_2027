package first.robot.subsystems.drive;

import first.robot.Constants.DriveConstants;
import org.wpilib.hardware.imu.OnboardIMU;

/** IO implementation for the SystemCore onboard IMU. */
public class GyroIOOnboardIMU implements GyroIO {
    private final OnboardIMU imu = new OnboardIMU(OnboardIMU.MountOrientation.FLAT);
    private final double sign; // +1.0 normal, -1.0 if the gyro is mounted reversed

    public GyroIOOnboardIMU() {
        if (DriveConstants.GYRO_REVERSED) {
            sign = -1.0;
        } else {
            sign = 1.0;
        }
    }

    @Override
    public void updateStates(GyroIOStates states) {
        // The OnboardIMU API has no "connected" status; it is built into SystemCore.
        states.connected = true;
        states.yawPosition = imu.getRotation2d().times(sign);
        states.yawVelocityRadPerSec = imu.getGyroRateZ() * sign;
    }

    @Override
    public void resetYaw() {
        imu.resetYaw();
    }
}
