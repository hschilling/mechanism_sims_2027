package first.robot;

import first.robot.Constants.DriveConstants;
import first.robot.Constants.SwerveSimConstants;
import first.robot.subsystems.arm.Arm;
import first.robot.subsystems.arm.ArmConfig;
import first.robot.subsystems.arm.ArmIO;
import first.robot.subsystems.arm.ArmIOSim;
import first.robot.subsystems.arm.ArmIOSpark;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.GyroIO;
import first.robot.subsystems.drive.GyroIOOnboardIMU;
import first.robot.subsystems.drive.SwerveModule;
import first.robot.subsystems.drive.SwerveModuleConfig;
import first.robot.subsystems.drive.SwerveModuleIO;
import first.robot.subsystems.drive.SwerveModuleIOSpark;
import first.robot.subsystems.drive.SwerveModuleIOSparkSim;
import first.robot.subsystems.drive.SwerveModuleIOWpilibSim;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.elevator.ElevatorConfig;
import first.robot.subsystems.elevator.ElevatorIO;
import first.robot.subsystems.elevator.ElevatorIOSim;
import first.robot.subsystems.elevator.ElevatorIOSpark;
import first.robot.subsystems.flywheel.Flywheel;
import first.robot.subsystems.flywheel.FlywheelConfig;
import first.robot.subsystems.flywheel.FlywheelIO;
import first.robot.subsystems.flywheel.FlywheelIOSim;
import first.robot.subsystems.flywheel.FlywheelIOSpark;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;

/**
 * Builds the robot's subsystems. It figures out which robot the code is running on (from the
 * SystemCore serial number) and picks the right config and IO for that robot. RobotContainer only
 * sees the finished subsystems.
 */
public class BuildSubsystem {
    private static final String ALPHA_SERIAL_NUMBER = "e87b5936b6127978";
    // TODO: fake serial numbers for now. Replace with the real ones.
    private static final String BETA_SERIAL_NUMBER = "FAKE-BETA-SERIAL";
    private static final String COMP_SERIAL_NUMBER = "FAKE-COMP-SERIAL";

    public enum RobotType {
        ALPHA,
        BETA,
        COMP,
        SIM,
        UNKNOWN
    }

    private static RobotType robotType = RobotType.UNKNOWN;

    public BuildSubsystem() {
        String serialNum = RobotController.getSerialNumber();
        if (serialNum == null) {
            serialNum = "";
        }

        if (RobotBase.isSimulation()) {
            robotType = RobotType.SIM;
            serialNum = "simulation";
        } else if (ALPHA_SERIAL_NUMBER.equalsIgnoreCase(serialNum)) {
            robotType = RobotType.ALPHA;
        } else if (BETA_SERIAL_NUMBER.equalsIgnoreCase(serialNum)) {
            robotType = RobotType.BETA;
        } else if (COMP_SERIAL_NUMBER.equalsIgnoreCase(serialNum)) {
            robotType = RobotType.COMP;
        } else {
            // Crash on purpose: if we can't tell which robot this is, nothing will work
            // as expected, and we want to know right away.
            robotType = RobotType.UNKNOWN;
            throw new RuntimeException(
                    "UNKNOWN SERIAL NUMBER (cannot identify robot based on SystemCore). Serial number: "
                            + serialNum);
        }

        Telemetry.log("Robot/SerialNumber", serialNum);
        Telemetry.log("Robot/RobotType", robotType.name());
    }

    public static RobotType getRobotType() {
        return robotType;
    }

    public Flywheel buildFlywheel() {
        FlywheelConfig config;
        FlywheelIO io;

        if (robotType == RobotType.SIM) {
            config = FlywheelConfig.alpha();
            io = new FlywheelIOSim(config);
        } else if (robotType == RobotType.ALPHA) {
            config = FlywheelConfig.alpha();
            io = new FlywheelIOSpark(config);
        } else if (robotType == RobotType.BETA) {
            config = FlywheelConfig.beta();
            io = new FlywheelIOSpark(config);
        } else if (robotType == RobotType.COMP) {
            // TODO: comp has no config of its own yet, so it uses beta's.
            config = FlywheelConfig.beta();
            io = new FlywheelIOSpark(config);
        } else {
            throw new RuntimeException("Cannot build flywheel for robot type " + robotType);
        }

        return new Flywheel(io);
    }

    public Elevator buildElevator() {
        ElevatorConfig config;
        ElevatorIO io;

        if (robotType == RobotType.SIM) {
            config = ElevatorConfig.alpha();
            io = new ElevatorIOSim(config);
        } else if (robotType == RobotType.ALPHA) {
            config = ElevatorConfig.alpha();
            io = new ElevatorIOSpark(config);
        } else if (robotType == RobotType.BETA) {
            config = ElevatorConfig.beta();
            io = new ElevatorIOSpark(config);
        } else if (robotType == RobotType.COMP) {
            // TODO: comp has no config of its own yet, so it uses beta's.
            config = ElevatorConfig.beta();
            io = new ElevatorIOSpark(config);
        } else {
            throw new RuntimeException("Cannot build elevator for robot type " + robotType);
        }

        return new Elevator(io, config.maxHeightMeters());
    }

    public Arm buildArm() {
        ArmConfig config;
        ArmIO io;

        if (robotType == RobotType.SIM) {
            config = ArmConfig.alpha();
            io = new ArmIOSim(config);
        } else if (robotType == RobotType.ALPHA) {
            config = ArmConfig.alpha();
            io = new ArmIOSpark(config);
        } else if (robotType == RobotType.BETA) {
            config = ArmConfig.beta();
            io = new ArmIOSpark(config);
        } else if (robotType == RobotType.COMP) {
            // TODO: comp has no config of its own yet, so it uses beta's.
            config = ArmConfig.beta();
            io = new ArmIOSpark(config);
        } else {
            throw new RuntimeException("Cannot build arm for robot type " + robotType);
        }

        return new Arm(io, config.armLengthMeters());
    }

    /**
     * Builds the swerve drive: four SwerveModules plus a gyro. Each SwerveModule wraps a
     * SwerveModuleIO, which is SwerveModuleIOWpilibSim in simulation and SwerveModuleIOSpark on a
     * real robot. Same idea as buildDriveSubsystem() in the main 2027 repo's SubsystemFactory.
     */
    public Drive buildDrive() {
        GyroIO gyroIO;

        if (robotType == RobotType.SIM) {
            // No gyro in sim. The empty GyroIO reports connected = false, so Drive
            // estimates the heading from the module movement.
            gyroIO = new GyroIO() {};
        } else if (robotType == RobotType.ALPHA
                || robotType == RobotType.BETA
                || robotType == RobotType.COMP) {
            gyroIO = new GyroIOOnboardIMU();
        } else {
            throw new RuntimeException("Cannot build drive for robot type " + robotType);
        }

        // TODO: beta and comp have no module config of their own yet, so every
        // robot uses SwerveModuleConfig.alpha().
        return new Drive(
                buildSwerveModule(
                        SwerveModuleConfig.alpha(
                                DriveConstants.FRONT_LEFT_DRIVING_CANID,
                                DriveConstants.FRONT_LEFT_TURNING_CANID,
                                DriveConstants.FRONT_LEFT_CHASSIS_ANGULAR_OFFSET_RADIANS),
                        "FrontLeft"),
                buildSwerveModule(
                        SwerveModuleConfig.alpha(
                                DriveConstants.FRONT_RIGHT_DRIVING_CANID,
                                DriveConstants.FRONT_RIGHT_TURNING_CANID,
                                DriveConstants.FRONT_RIGHT_CHASSIS_ANGULAR_OFFSET_RADIANS),
                        "FrontRight"),
                buildSwerveModule(
                        SwerveModuleConfig.alpha(
                                DriveConstants.REAR_LEFT_DRIVING_CANID,
                                DriveConstants.REAR_LEFT_TURNING_CANID,
                                DriveConstants.REAR_LEFT_CHASSIS_ANGULAR_OFFSET_RADIANS),
                        "RearLeft"),
                buildSwerveModule(
                        SwerveModuleConfig.alpha(
                                DriveConstants.REAR_RIGHT_DRIVING_CANID,
                                DriveConstants.REAR_RIGHT_TURNING_CANID,
                                DriveConstants.REAR_RIGHT_CHASSIS_ANGULAR_OFFSET_RADIANS),
                        "RearRight"),
                gyroIO);
    }

    /**
     * Wraps the right SwerveModuleIO for this robot in a SwerveModule. In sim,
     * SwerveSimConstants.USE_REV_SPARK_SIM picks which simulation to use.
     */
    private SwerveModule buildSwerveModule(SwerveModuleConfig config, String name) {
        SwerveModuleIO io;
        if (robotType != RobotType.SIM) {
            io = new SwerveModuleIOSpark(config);
        } else if (SwerveSimConstants.USE_REV_SPARK_SIM) {
            io = new SwerveModuleIOSparkSim(config);
        } else {
            io = new SwerveModuleIOWpilibSim(config);
        }
        return new SwerveModule(io, config.chassisAngularOffset(), name);
    }
}
