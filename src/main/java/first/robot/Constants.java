// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean
 * constants. This class should not be used for any other purpose. All constants
 * should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  // Robot main loop period in seconds: 0.02 s = 20 ms = 50 loops per second
  // (the TimedRobot default). Robot passes this to TimedRobot, so it is the
  // same value Robot.getPeriod() returns. Use this anywhere code needs the loop
  // time (sim update steps, motion profiles) instead of writing 0.02.
  public static final double kLoopPeriodSeconds = 0.02;

  public static class OperatorConstants {
    public static final int DRIVER_CONTROLLER_PORT = 0;
    public static final double kDriveDeadband = 0.05;
  }

  public static class CanIDs {
    public static final int ELEVATOR_CANID = 51;
    public static final int FLYWHEEL_CANID = 52;
    public static final int ARM_CANID = 53;

    // Second motors (followers) for mechanisms with two motors. Used by the beta
    // configs. TODO: placeholder IDs; set these to match the real wiring.
    public static final int ELEVATOR_FOLLOWER_CANID = 54;
    public static final int FLYWHEEL_FOLLOWER_CANID = 55;
    public static final int ARM_FOLLOWER_CANID = 56;

    // Use this as the follower CAN ID when a mechanism has only one motor.
    public static final int NO_FOLLOWER = -1;

  }

  public static final class DriveConstants {
    // Driving Parameters - Note that these are not the maximum capable speeds of
    // the robot, rather the allowed maximum speeds
    public static final double kMaxVelocityMetersPerSecond = 4.8;
    public static final double kMaxAngularVelocity = 2 * Math.PI; // radians per second

    // Chassis configuration
    public static final double kTrackWidth = Units.inchesToMeters(22.5);
    // Distance between centers of right and left wheels on robot
    public static final double kWheelBase = Units.inchesToMeters(22.5);
    // Distance between front and back wheels on robot
    public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
        new Translation2d(kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    // Angular offsets of the modules relative to the chassis in radians
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    public static final double kFrontRightChassisAngularOffset = 0;
    public static final double kRearLeftChassisAngularOffset = Math.PI;
    public static final double kRearRightChassisAngularOffset = Math.PI / 2;

    // SPARK MAX CAN bus ports
    public static final CANPort kFrontLeftBusId = CANPort.CAN_S0;
    public static final CANPort kRearLeftBusId = CANPort.CAN_S0;
    public static final CANPort kFrontRightBusId = CANPort.CAN_S0;
    public static final CANPort kRearRightBusId = CANPort.CAN_S0;

    // SPARK MAX CAN IDs
    public static final int kFrontLeftDrivingCanId = 41;
    public static final int kRearLeftDrivingCanId = 21;
    public static final int kFrontRightDrivingCanId = 31;
    public static final int kRearRightDrivingCanId = 11;

    public static final int kFrontLeftTurningCanId = 42;
    public static final int kRearLeftTurningCanId = 22;
    public static final int kFrontRightTurningCanId = 32;
    public static final int kRearRightTurningCanId = 12;

    // Pigeon 2 gyro CAN ID (only used if GyroIOPigeon2 is used)
    public static final int kPigeonCanId = 3;

    public static final boolean kGyroReversed = false;
  }

  public static final class ModuleConstants {
    // The MAXSwerve module can be configured with one of three pinion gears: 12T,
    // 13T, or 14T. This changes the drive speed of the module (a pinion gear with
    // more teeth will result in a robot that drives faster).
    public static final int kDrivingMotorPinionTeeth = 14;

    // Calculations required for driving motor conversion factors and feed forward
    public static final double kDrivingMotorFreeSpeedRps = VortexMotorConstants.kFreeSpeedRpm / 60;
    public static final double kWheelDiameterMeters = 0.0762;
    public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
    // 45 teeth on the wheel's bevel gear, 22 teeth on the first-stage spur gear, 15
    // teeth on the bevel pinion
    public static final double kDrivingMotorReduction = (45.0 * 22) / (kDrivingMotorPinionTeeth * 15);
    public static final double kDriveWheelFreeSpeedRps = (kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters)
        / kDrivingMotorReduction;

    // SPARK encoders report native units (rotations and RPM), so these factors
    // convert them to mechanism units.
    public static final double kDrivingEncoderPositionFactor = kWheelCircumferenceMeters / kDrivingMotorReduction; // meters
                                                                                                                   // per
                                                                                                                   // rotation
    public static final double kDrivingEncoderVelocityFactor = kDrivingEncoderPositionFactor / 60.0; // meters per
                                                                                                     // second per RPM
    public static final double kTurningEncoderPositionFactor = 2 * Math.PI; // radians per rotation

    public static final class NeoMotorConstants {
      public static final double kFreeSpeedRpm = 5676;
    }

    public static final class VortexMotorConstants {
      public static final double kFreeSpeedRpm = 6784;
    }
  }

  /**
   * Values used ONLY by the drive simulation. The real robot never reads these.
   * The drive gear ratio and wheel size are NOT here: the sims read them from
   * ModuleConstants, the same place the real robot does, so changing the
   * pinion changes both.
   */
  public static final class SwerveSimConstants {
    // Which swerve module simulation to use:
    // true -> SwerveModuleIOSparkSim: runs the REAL SPARK code and config
    // (gains, current limits, wrapping) in REV's SPARK simulator. Same
    // pattern as the arm, elevator, and flywheel sims. Recommended.
    // false -> SwerveModuleIOWpilibSim: WPILib-only physics and PID, using
    // the sim-only gains below. Useful if the real SPARK gains aren't
    // tuned yet, or to compare against the REV simulator.
    public static final boolean kUseRevSparkSim = true;

    // ---- Physics: used by BOTH sims ----
    // Moment of inertia in kg*m^2, at the OUTPUT side of each gearbox.
    // Drive: stands in for 1/4 of the robot's mass on each wheel, roughly
    // (robot mass / 4) * wheelRadius^2. TODO: estimate from the real robot.
    public static final double kDriveMomentOfInertia = 0.025;
    public static final double kTurnMomentOfInertia = 0.004;

    // MAXSwerve steering gearbox: motor turns per module turn (about 46.4:1).
    // Only the sim needs this. The real robot's absolute encoder is on the
    // module output, so it reads the module angle directly.
    public static final double kTurningMotorReduction = 9424.0 / 203.0;

    // ---- Gains: used ONLY by SwerveModuleIOWpilibSim ----
    // (SwerveModuleIOSparkSim uses the real SPARK gains in SwerveModuleConfig.)
    // Drive velocity PID. kP units: volts per (wheel rad/s) of error.
    public static final double kDriveSimP = 0.05;
    public static final double kDriveSimD = 0.0;

    // Drive feedforward. kS units: volts. kV units: volts per (wheel rad/s).
    // kV is computed, so it stays right if the pinion changes:
    // DCMotor.Kv is MOTOR rad/s per volt. Dividing by the reduction gives
    // WHEEL rad/s per volt. Flipping it gives volts per wheel rad/s.
    // (For the 14T pinion this is about 0.078.)
    public static final double kDriveSimKs = 0.0;
    public static final double kDriveSimKv = ModuleConstants.kDrivingMotorReduction / DCMotor.getNeoVortex(1).Kv;

    // Turn position PID. kP units: volts per radian of error.
    public static final double kTurnSimP = 8.0;
    public static final double kTurnSimD = 0.0;
  }

}
