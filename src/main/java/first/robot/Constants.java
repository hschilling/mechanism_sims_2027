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
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
    // Robot main loop period in seconds: 0.02 s = 20 ms = 50 loops per second
    // (the TimedRobot default). Robot passes this to TimedRobot, so it is the
    // same value Robot.getPeriod() returns. Use this anywhere code needs the loop
    // time (sim update steps, motion profiles) instead of writing 0.02.
    public static final double LOOP_PERIOD_SECONDS = 0.02;

    public static final class OperatorConstants {
        public static final int DRIVER_CONTROLLER_PORT = 0;
        public static final double DRIVE_DEADBAND = 0.05;
    }

    public static final class CanIDs {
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
        public static final double MAX_VELOCITY_METERS_PER_SEC = 4.8;
        public static final double MAX_ANGULAR_VELOCITY_RAD_PER_SEC = 2 * Math.PI;

        // Chassis configuration
        // Distance between centers of right and left wheels on robot
        public static final double TRACK_WIDTH_METERS = Units.inchesToMeters(22.5);
        // Distance between front and back wheels on robot
        public static final double WHEEL_BASE_METERS = Units.inchesToMeters(22.5);
        public static final SwerveDriveKinematics DRIVE_KINEMATICS =
                new SwerveDriveKinematics(
                        new Translation2d(WHEEL_BASE_METERS / 2, TRACK_WIDTH_METERS / 2),
                        new Translation2d(WHEEL_BASE_METERS / 2, -TRACK_WIDTH_METERS / 2),
                        new Translation2d(-WHEEL_BASE_METERS / 2, TRACK_WIDTH_METERS / 2),
                        new Translation2d(-WHEEL_BASE_METERS / 2, -TRACK_WIDTH_METERS / 2));

        // Angular offsets of the modules relative to the chassis in radians
        public static final double FRONT_LEFT_CHASSIS_ANGULAR_OFFSET_RADIANS = -Math.PI / 2;
        public static final double FRONT_RIGHT_CHASSIS_ANGULAR_OFFSET_RADIANS = 0;
        public static final double REAR_LEFT_CHASSIS_ANGULAR_OFFSET_RADIANS = Math.PI;
        public static final double REAR_RIGHT_CHASSIS_ANGULAR_OFFSET_RADIANS = Math.PI / 2;

        // SPARK MAX CAN bus ports
        public static final CANPort FRONT_LEFT_BUS_ID = CANPort.CAN_S0;
        public static final CANPort REAR_LEFT_BUS_ID = CANPort.CAN_S0;
        public static final CANPort FRONT_RIGHT_BUS_ID = CANPort.CAN_S0;
        public static final CANPort REAR_RIGHT_BUS_ID = CANPort.CAN_S0;

        // SPARK MAX CAN IDs
        public static final int FRONT_LEFT_DRIVING_CANID = 41;
        public static final int REAR_LEFT_DRIVING_CANID = 21;
        public static final int FRONT_RIGHT_DRIVING_CANID = 31;
        public static final int REAR_RIGHT_DRIVING_CANID = 11;

        public static final int FRONT_LEFT_TURNING_CANID = 42;
        public static final int REAR_LEFT_TURNING_CANID = 22;
        public static final int FRONT_RIGHT_TURNING_CANID = 32;
        public static final int REAR_RIGHT_TURNING_CANID = 12;

        // Pigeon 2 gyro CAN ID (only used if GyroIOPigeon2 is used)
        public static final int PIGEON_CANID = 3;

        public static final boolean GYRO_REVERSED = false;
    }

    public static final class ModuleConstants {
        // The MAXSwerve module can be configured with one of three pinion gears: 12T,
        // 13T, or 14T. This changes the drive speed of the module (a pinion gear with
        // more teeth will result in a robot that drives faster).
        public static final int DRIVING_MOTOR_PINION_TEETH = 14;

        // Calculations required for driving motor conversion factors and feed forward
        public static final double DRIVING_MOTOR_FREE_SPEED_RPS =
                VortexMotorConstants.FREE_SPEED_RPM / 60;
        public static final double WHEEL_DIAMETER_METERS = 0.0762;
        public static final double WHEEL_CIRCUMFERENCE_METERS = WHEEL_DIAMETER_METERS * Math.PI;
        // 45 teeth on the wheel's bevel gear, 22 teeth on the first-stage spur gear, 15
        // teeth on the bevel pinion
        public static final double DRIVING_MOTOR_REDUCTION =
                (45.0 * 22) / (DRIVING_MOTOR_PINION_TEETH * 15);
        // Wheel rotations per second times circumference gives meters per second.
        public static final double DRIVE_WHEEL_FREE_SPEED_METERS_PER_SEC =
                (DRIVING_MOTOR_FREE_SPEED_RPS * WHEEL_CIRCUMFERENCE_METERS)
                        / DRIVING_MOTOR_REDUCTION;

        // SPARK encoders report native units (rotations and RPM), so these factors
        // convert them to mechanism units.
        // Meters per motor rotation.
        public static final double DRIVING_ENCODER_POSITION_FACTOR =
                WHEEL_CIRCUMFERENCE_METERS / DRIVING_MOTOR_REDUCTION;
        // Meters per second per motor RPM.
        public static final double DRIVING_ENCODER_VELOCITY_FACTOR =
                DRIVING_ENCODER_POSITION_FACTOR / 60.0;
        // Radians per rotation of the turning absolute encoder.
        public static final double TURNING_ENCODER_POSITION_FACTOR = 2 * Math.PI;

        public static final class NeoMotorConstants {
            public static final double FREE_SPEED_RPM = 5676;
        }

        public static final class VortexMotorConstants {
            public static final double FREE_SPEED_RPM = 6784;
        }
    }

    /**
     * Values used ONLY by the drive simulation. The real robot never reads these. The drive gear
     * ratio and wheel size are NOT here: the sims read them from ModuleConstants, the same place
     * the real robot does, so changing the pinion changes both.
     */
    public static final class SwerveSimConstants {
        // Which swerve module simulation to use:
        // true -> SwerveModuleIOSparkSim: runs the REAL SPARK code and config
        // (gains, current limits, wrapping) in REV's SPARK simulator. Same
        // pattern as the arm, elevator, and flywheel sims. Recommended.
        // false -> SwerveModuleIOWpilibSim: WPILib-only physics and PID, using
        // the sim-only gains below. Useful if the real SPARK gains aren't
        // tuned yet, or to compare against the REV simulator.
        public static final boolean USE_REV_SPARK_SIM = true;

        // ---- Physics: used by BOTH sims ----
        // Moment of inertia in kg*m^2, at the OUTPUT side of each gearbox.
        // Drive: stands in for 1/4 of the robot's mass on each wheel, roughly
        // (robot mass / 4) * wheelRadius^2. TODO: estimate from the real robot.
        public static final double DRIVE_MOMENT_OF_INERTIA = 0.025;
        public static final double TURN_MOMENT_OF_INERTIA = 0.004;

        // MAXSwerve steering gearbox: motor turns per module turn (about 46.4:1).
        // Only the sim needs this. The real robot's absolute encoder is on the
        // module output, so it reads the module angle directly.
        public static final double TURNING_MOTOR_REDUCTION = 9424.0 / 203.0;

        // ---- Gains: used ONLY by SwerveModuleIOWpilibSim ----
        // (SwerveModuleIOSparkSim uses the real SPARK gains in SwerveModuleConfig.)
        // Drive velocity PID. kP units: volts per (wheel rad/s) of error.
        public static final double DRIVE_SIM_P = 0.05;
        public static final double DRIVE_SIM_D = 0.0;

        // Drive feedforward. kS units: volts. kV units: volts per (wheel rad/s).
        // kV is computed, so it stays right if the pinion changes:
        // DCMotor.Kv is MOTOR rad/s per volt. Dividing by the reduction gives
        // WHEEL rad/s per volt. Flipping it gives volts per wheel rad/s.
        // (For the 14T pinion this is about 0.078.)
        public static final double DRIVE_SIM_KS = 0.0;
        public static final double DRIVE_SIM_KV =
                ModuleConstants.DRIVING_MOTOR_REDUCTION / DCMotor.getNeoVortex(1).Kv;

        // Turn position PID. kP units: volts per radian of error.
        public static final double TURN_SIM_P = 8.0;
        public static final double TURN_SIM_D = 0.0;
    }
}
