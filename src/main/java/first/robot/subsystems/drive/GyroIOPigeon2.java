// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package first.robot.subsystems.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import first.robot.Constants.DriveConstants;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

/** IO implementation for Pigeon 2. */
public class GyroIOPigeon2 implements GyroIO {
    // How often the Pigeon sends yaw, in Hz (times per second).
    private static final double YAW_UPDATE_FREQUENCY_HZ = 100.0;

    private final Pigeon2 pigeon =
            new Pigeon2(DriveConstants.PIGEON_CAN_ID, new CANBus(CANPort.CAN_S0));
    private final StatusSignal<Angle> yaw = pigeon.getYaw();
    private final StatusSignal<AngularVelocity> yawVelocity = pigeon.getAngularVelocityZWorld();

    public GyroIOPigeon2() {
        pigeon.getConfigurator().apply(new Pigeon2Configuration());
        pigeon.getConfigurator().setYaw(0.0);
        yaw.setUpdateFrequency(YAW_UPDATE_FREQUENCY_HZ);
        yawVelocity.setUpdateFrequency(50.0);
        pigeon.optimizeBusUtilization();
    }

    @Override
    public void updateStates(GyroIOStates states) {
        states.connected = BaseStatusSignal.refreshAll(yaw, yawVelocity).equals(StatusCode.OK);
        states.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
        states.yawVelocityRadPerSec = Units.degreesToRadians(yawVelocity.getValueAsDouble());
    }

    @Override
    public void resetYaw() {
        pigeon.setYaw(0.0);
    }
}
