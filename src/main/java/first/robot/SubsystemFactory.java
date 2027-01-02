package first.robot;

import first.robot.Constants.SwerveSimConstants;
import first.robot.subsystems.arm.Arm;
import first.robot.subsystems.arm.ArmConfig;
import first.robot.subsystems.arm.ArmIOSim;
import first.robot.subsystems.arm.ArmIOSpark;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveConfig;
import first.robot.subsystems.drive.GyroIO;
import first.robot.subsystems.drive.GyroIONone;
import first.robot.subsystems.drive.GyroIOPigeon2;
import first.robot.subsystems.drive.SwerveModule;
import first.robot.subsystems.drive.SwerveModuleConfig;
import first.robot.subsystems.drive.SwerveModuleIO;
import first.robot.subsystems.drive.SwerveModuleIOSpark;
import first.robot.subsystems.drive.SwerveModuleIOSparkSim;
import first.robot.subsystems.drive.SwerveModuleIOWpilibSim;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.elevator.ElevatorConfig;
import first.robot.subsystems.elevator.ElevatorIOSim;
import first.robot.subsystems.elevator.ElevatorIOSpark;
import first.robot.subsystems.flywheel.Flywheel;
import first.robot.subsystems.flywheel.FlywheelConfig;
import first.robot.subsystems.flywheel.FlywheelIOSim;
import first.robot.subsystems.flywheel.FlywheelIOSpark;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;

/**
 * Builds the robot's subsystems. It figures out which robot the code is running on (from the
 * SystemCore serial number) and picks the right config for that robot. Separately, it picks sim or
 * real IO with {@code RobotBase.isSimulation()}. RobotContainer only sees the finished subsystems.
 */
public class SubsystemFactory {
    private static final String ALPHA_SERIAL_NUMBER = "e87b5936b6127978";
    // TODO: fake serial numbers for now. Replace with the real ones.
    private static final String BETA_SERIAL_NUMBER = "FAKE-BETA-SERIAL";
    private static final String COMP_SERIAL_NUMBER = "FAKE-COMP-SERIAL";

    // Which robot the simulator pretends to be. Change this one line to sim beta.
    private static final RobotType SIM_ROBOT = RobotType.ALPHA;

    public enum RobotType {
        ALPHA,
        BETA,
        COMP
    }

    private final RobotType robotType;
    private final boolean simulated;

    public SubsystemFactory() {
        simulated = RobotBase.isSimulation();
        String serialNum = RobotController.getSerialNumber();
        if (serialNum == null) {
            serialNum = "";
        }

        if (simulated) {
            robotType = SIM_ROBOT;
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
            throw new RuntimeException(
                    "UNKNOWN SERIAL NUMBER (cannot identify robot based on SystemCore). Serial number: "
                            + serialNum);
        }

        Telemetry.log("Robot/SerialNumber", serialNum);
        Telemetry.log("Robot/RobotType", robotType.name());
        Telemetry.log("Robot/Simulated", simulated);
    }

    public Flywheel buildFlywheel() {
        // TODO: comp has no config of its own yet, so it uses beta's.
        FlywheelConfig config = FlywheelConfig.alpha();
        if (robotType != RobotType.ALPHA) {
            config = FlywheelConfig.beta();
        }

        if (simulated) {
            return new Flywheel(new FlywheelIOSim(config));
        }
        return new Flywheel(new FlywheelIOSpark(config));
    }

    public Elevator buildElevator() {
        // TODO: comp has no config of its own yet, so it uses beta's.
        ElevatorConfig config = ElevatorConfig.alpha();
        if (robotType != RobotType.ALPHA) {
            config = ElevatorConfig.beta();
        }

        if (simulated) {
            return new Elevator(new ElevatorIOSim(config), config);
        }
        return new Elevator(new ElevatorIOSpark(config), config);
    }

    public Arm buildArm() {
        // TODO: comp has no config of its own yet, so it uses beta's.
        ArmConfig config = ArmConfig.alpha();
        if (robotType != RobotType.ALPHA) {
            config = ArmConfig.beta();
        }

        if (simulated) {
            return new Arm(new ArmIOSim(config), config);
        }
        return new Arm(new ArmIOSpark(config), config);
    }

    /**
     * Builds the swerve drive: four SwerveModules plus a gyro. Each SwerveModule wraps a
     * SwerveModuleIO, which is a sim IO in simulation and SwerveModuleIOSpark on a real robot. Same
     * idea as buildDriveSubsystem() in the main 2027 repo's SubsystemFactory.
     */
    public Drive buildDrive() {
        // TODO: comp has no config of its own yet, so it uses beta's.
        DriveConfig config = DriveConfig.alpha();
        if (robotType != RobotType.ALPHA) {
            config = DriveConfig.beta();
        }

        // No gyro in sim. The empty GyroIONone reports connected = false, so Drive
        // estimates the heading from the module movement.
        GyroIO gyroIO = new GyroIONone();
        if (!simulated) {
            gyroIO = new GyroIOPigeon2(config.gyroReversed());
        }

        return new Drive(
                config,
                buildSwerveModule(config.frontLeft(), "FrontLeft"),
                buildSwerveModule(config.frontRight(), "FrontRight"),
                buildSwerveModule(config.rearLeft(), "RearLeft"),
                buildSwerveModule(config.rearRight(), "RearRight"),
                gyroIO);
    }

    /**
     * Wraps the right SwerveModuleIO for this robot in a SwerveModule. In sim,
     * SwerveSimConstants.USE_REV_SPARK_SIM picks which simulation to use.
     */
    private SwerveModule buildSwerveModule(SwerveModuleConfig config, String name) {
        SwerveModuleIO io;
        if (!simulated) {
            io = new SwerveModuleIOSpark(config);
        } else if (SwerveSimConstants.USE_REV_SPARK_SIM) {
            io = new SwerveModuleIOSparkSim(config);
        } else {
            io = new SwerveModuleIOWpilibSim(config);
        }
        return new SwerveModule(io, config.chassisAngularOffsetRadians(), name);
    }
}
