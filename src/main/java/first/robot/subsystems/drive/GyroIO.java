// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//

package first.robot.subsystems.drive;

import org.wpilib.math.geometry.Rotation2d;

public interface GyroIO {
    public static class GyroIOStates {
        public boolean connected = false;
        public Rotation2d yawPosition = Rotation2d.ZERO;
        public double yawVelocityRadPerSec = 0.0;
    }

    public default void updateStates(GyroIOStates states) {}

    /** Sets the current yaw to zero. */
    public default void resetYaw() {}
}
