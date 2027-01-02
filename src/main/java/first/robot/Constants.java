// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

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

    public static final class CanIds {
        public static final int ELEVATOR_CAN_ID = 51;
        public static final int FLYWHEEL_CAN_ID = 52;
        public static final int ARM_CAN_ID = 53;

        // Second motors (followers) for mechanisms with two motors. Used by the beta
        // configs. TODO: placeholder IDs; set these to match the real wiring.
        public static final int ELEVATOR_FOLLOWER_CAN_ID = 54;
        public static final int FLYWHEEL_FOLLOWER_CAN_ID = 55;
        public static final int ARM_FOLLOWER_CAN_ID = 56;

        // Drive modules: drive (Vortex) and turn (MAX) SPARKs. Module order: front left,
        // front right, rear left, rear right.
        public static final int FRONT_LEFT_DRIVE_CAN_ID = 41;
        public static final int FRONT_LEFT_TURN_CAN_ID = 42;
        public static final int FRONT_RIGHT_DRIVE_CAN_ID = 31;
        public static final int FRONT_RIGHT_TURN_CAN_ID = 32;
        public static final int REAR_LEFT_DRIVE_CAN_ID = 21;
        public static final int REAR_LEFT_TURN_CAN_ID = 22;
        public static final int REAR_RIGHT_DRIVE_CAN_ID = 11;
        public static final int REAR_RIGHT_TURN_CAN_ID = 12;

        // Pigeon 2 gyro (only used if GyroIOPigeon2 is used).
        public static final int PIGEON_CAN_ID = 3;

        // Use this as the follower CAN ID when a mechanism has only one motor.
        public static final int NO_FOLLOWER = -1;
    }

    /**
     * Values used ONLY by the drive simulation. The real robot never reads these. The drive gear
     * ratio, wheel size, and motor models are NOT here: the sims read them from SwerveModuleConfig,
     * the same place the real robot does, so changing the pinion changes both.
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
        public static final double DRIVE_MOMENT_OF_INERTIA_KG_METERS_SQ = 0.025;
        public static final double TURN_MOMENT_OF_INERTIA_KG_METERS_SQ = 0.004;

        // MAXSwerve steering gearbox: motor turns per module turn (about 46.4:1).
        // Only the sim needs this. The real robot's absolute encoder is on the
        // module output, so it reads the module angle directly.
        public static final double TURN_MOTOR_REDUCTION = 9424.0 / 203.0;

        // ---- Gains: used ONLY by SwerveModuleIOWpilibSim ----
        // (SwerveModuleIOSparkSim uses the real SPARK gains in SwerveModuleConfig.)
        // Drive velocity PID. kP units: volts per (wheel rad/s) of error.
        public static final double DRIVE_SIM_P = 0.05;
        public static final double DRIVE_SIM_D = 0.0;

        // Drive feedforward. kS units: volts. (kV is computed from the module config in
        // SwerveModuleIOWpilibSim, so it stays right if the pinion or motor changes.)
        public static final double DRIVE_SIM_KS = 0.0;

        // Turn position PID. kP units: volts per radian of error.
        public static final double TURN_SIM_P = 8.0;
        public static final double TURN_SIM_D = 0.0;
    }
}
