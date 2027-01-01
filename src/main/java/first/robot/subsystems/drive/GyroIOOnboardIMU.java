package first.robot.subsystems.drive;

import org.wpilib.hardware.imu.OnboardIMU;

import first.robot.Constants.DriveConstants;

/** IO implementation for the SystemCore onboard IMU. */
public class GyroIOOnboardIMU implements GyroIO {
  private final OnboardIMU imu = new OnboardIMU(OnboardIMU.MountOrientation.FLAT);
  private final double sign = DriveConstants.kGyroReversed ? -1.0 : 1.0;

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    // The OnboardIMU API has no "connected" status; it is built into SystemCore.
    inputs.connected = true;
    inputs.yawPosition = imu.getRotation2d().times(sign);
    inputs.yawVelocityRadPerSec = imu.getGyroRateZ() * sign;
  }

  @Override
  public void resetYaw() {
    imu.resetYaw();
  }
}
