// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//

package first.robot.subsystems.drive;

import org.wpilib.math.geometry.Rotation2d;

/**
 * Gyro hardware layer interface (IO layer): {@code updateStates} plus setters. Units: radians,
 * rad/s. Counterclockwise is positive.
 */
public interface GyroIO {
    class GyroIOStates {
        public boolean connected = false;
        public Rotation2d yawPosition = Rotation2d.ZERO;
        public double yawVelocityRadPerSec = 0.0;
    }

    /** Updates the states object with the latest sensor readings. */
    void updateStates(GyroIOStates states);

    /** Sets the current yaw to zero. */
    void resetYaw();
}
