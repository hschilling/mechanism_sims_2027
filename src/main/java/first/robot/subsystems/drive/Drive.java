package first.robot.subsystems.drive;

import first.robot.Constants;
import java.util.Objects;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

/**
 * Swerve drive subsystem.
 *
 * <p>Drive does not know whether it is running on the real robot or in simulation.
 * BuildSubsystem.buildDrive() creates the four {@link SwerveModule}s (each wrapping a
 * SwerveModuleIOSpark, SwerveModuleIOSparkSim, or SwerveModuleIOWpilibSim) and the {@link GyroIO},
 * and passes them in. This is the same pattern as DriveSubsystem in the team's main 2027 repo.
 *
 * <pre>
 *   Drive -> SwerveModule (x4) -> SwerveModuleIO
 *                                   (SwerveModuleIOSpark | SwerveModuleIOSparkSim
 *                                    | SwerveModuleIOWpilibSim)
 *         -> GyroIO      (GyroIOOnboardIMU | empty GyroIO in sim)
 * </pre>
 *
 * Module order everywhere (arrays, kinematics): front left, front right, rear left, rear right.
 * This must match DriveConfig.kinematics().
 */
public class Drive extends SubsystemBase {
    private final DriveConfig config;
    private final SwerveDriveKinematics kinematics;
    private final SwerveModule frontLeft;
    private final SwerveModule frontRight;
    private final SwerveModule rearLeft;
    private final SwerveModule rearRight;

    // The gyro. In sim BuildSubsystem passes an empty GyroIO, which reports
    // connected = false, so periodic() estimates the heading from the modules.
    private final GyroIO gyroIO;
    private final GyroIO.GyroIOStates gyroStates = new GyroIO.GyroIOStates();

    // Raw heading from the gyro when it is connected, otherwise estimated from
    // module movement. ONLY odometry uses this. Everything else (field-relative
    // driving, getHeading) uses getRotation(), the pose's heading, so there is one
    // source of truth for "which way is the robot facing" (same as 6328).
    private Rotation2d rawGyroRotation = Rotation2d.ZERO;
    private double yawRateRadPerSec = 0.0;
    private SwerveModulePosition[] lastModulePositions;
    private double lastTimestamp;

    // Odometry class for tracking robot pose
    private final SwerveDriveOdometry odometry;

    private final Field2d field2d = new Field2d();

    /**
     * Creates the drive subsystem. Use BuildSubsystem.buildDrive() instead of calling this
     * directly.
     */
    public Drive(
            DriveConfig config,
            SwerveModule frontLeft,
            SwerveModule frontRight,
            SwerveModule rearLeft,
            SwerveModule rearRight,
            GyroIO gyroIO) {
        this.config = Objects.requireNonNull(config, "config is null");
        this.kinematics = config.kinematics();
        this.frontLeft = Objects.requireNonNull(frontLeft, "frontLeft module is null");
        this.frontRight = Objects.requireNonNull(frontRight, "frontRight module is null");
        this.rearLeft = Objects.requireNonNull(rearLeft, "rearLeft module is null");
        this.rearRight = Objects.requireNonNull(rearRight, "rearRight module is null");
        this.gyroIO = Objects.requireNonNull(gyroIO, "gyroIO is null");

        gyroIO.resetYaw();

        lastModulePositions = getModulePositions();
        lastTimestamp = Timer.getTimestamp();
        odometry = new SwerveDriveOdometry(kinematics, rawGyroRotation, lastModulePositions);

        // Usage reporting for MAXSwerve template
        HAL.reportUsage("RobotDrive", "REV_MaxSwerve");
    }

    @Override
    public void periodic() {
        // 1. Update the modules FIRST. This reads the sensors (and steps the
        // physics in sim), so odometry below uses this loop's positions.
        frontLeft.updateStates();
        frontRight.updateStates();
        rearLeft.updateStates();
        rearRight.updateStates();

        // 2. Update gyro angle
        gyroIO.updateStates(gyroStates);
        SwerveModulePosition[] modulePositions = getModulePositions();
        double now = Timer.getTimestamp(); // seconds
        double dt = now - lastTimestamp; // seconds

        if (gyroStates.connected) {
            // Use the real gyro angle
            rawGyroRotation = gyroStates.yawPosition;
            yawRateRadPerSec = gyroStates.yawVelocityRadPerSec;
        } else {
            // No gyro (sim, or gyro failed): use the angle change from the kinematics
            // and the module position changes since the last loop.
            // toTwist2d expects module distances in meters; twist.dtheta is radians.
            Twist2d twist = kinematics.toTwist2d(lastModulePositions, modulePositions);
            rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
            // rad / seconds = rad/s. Skip the divide if dt is ~0 (avoids divide-by-zero).
            if (dt > 1e-6) {
                yawRateRadPerSec = twist.dtheta / dt;
            } else {
                yawRateRadPerSec = 0.0;
            }
        }
        lastModulePositions = modulePositions;
        lastTimestamp = now;

        // 3. Update the odometry (expects a heading and module distances in meters)
        odometry.update(rawGyroRotation, modulePositions);
        field2d.setRobotPose(getPose());
        // Telemetry.log() takes a snapshot each time it is called, so the field
        // must be logged every loop or the dashboard never sees the new pose.
        Telemetry.log("Drive/Field", field2d);

        Telemetry.log("Drive/GyroConnected", gyroStates.connected);
    }

    /** Returns the current positions of the four modules (FL, FR, RL, RR). */
    private SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] {
            frontLeft.getPosition(),
            frontRight.getPosition(),
            rearLeft.getPosition(),
            rearRight.getPosition()
        };
    }

    /**
     * Returns the currently-estimated pose of the robot.
     *
     * @return The pose.
     */
    public Pose2d getPose() {
        return odometry.getPose();
    }

    /**
     * Returns the robot's heading on the field (the pose's rotation). Use this, not the raw gyro,
     * for anything that needs to know which way the robot faces. It includes any heading set by
     * resetOdometry() or zeroHeading().
     */
    public Rotation2d getRotation() {
        return getPose().getRotation();
    }

    /**
     * Resets the odometry to the specified pose. The gyro is not changed; odometry remembers the
     * difference between the raw gyro and the new heading.
     *
     * @param pose The pose to which to set the odometry.
     */
    // public void resetOdometry(Pose2d pose) {
    //   odometry.resetPosition(rawGyroRotation, getModulePositions(), pose);
    // }

    /**
     * Method to drive the robot using joystick info.
     *
     * @param xVelocity fraction of max speed (-1 to 1) (forward).
     * @param yVelocity fraction of max speed (-1 to 1) (sideways).
     * @param rot Angular rate of the robot. fraction of max speed (-1 to 1)
     * @param fieldRelative Whether the provided x and y velocities are relative to the field.
     */
    public void drive(double xVelocity, double yVelocity, double rot, boolean fieldRelative) {
        // Convert the commanded velocities into the correct units for the drivetrain
        double xVelocityDelivered = xVelocity * config.maxVelocityMetersPerSec();
        double yVelocityDelivered = yVelocity * config.maxVelocityMetersPerSec();
        double rotDelivered = rot * config.maxAngularVelocityRadPerSec();
        var chassisVelocities =
                new ChassisVelocities(xVelocityDelivered, yVelocityDelivered, rotDelivered);
        if (fieldRelative) {
            // Field heading from the pose, not the raw gyro (see getRotation()).
            chassisVelocities = chassisVelocities.toRobotRelative(getRotation());
        }
        chassisVelocities = chassisVelocities.discretize(Constants.LOOP_PERIOD_SECONDS);

        var swerveModuleVelocities =
                SwerveDriveKinematics.desaturateWheelVelocities(
                        kinematics.toWheelVelocities(chassisVelocities),
                        config.maxVelocityMetersPerSec());
        frontLeft.setDesiredVelocity(swerveModuleVelocities[0]);
        frontRight.setDesiredVelocity(swerveModuleVelocities[1]);
        rearLeft.setDesiredVelocity(swerveModuleVelocities[2]);
        rearRight.setDesiredVelocity(swerveModuleVelocities[3]);
    }

    /** Sets the wheels into an X formation to prevent movement. */
    public void setX() {
        frontLeft.setDesiredVelocity(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45)));
        frontRight.setDesiredVelocity(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45)));
        rearLeft.setDesiredVelocity(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45)));
        rearRight.setDesiredVelocity(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45)));
    }

    /**
     * Sets the swerve module velocities.
     *
     * @param desiredVelocities The desired SwerveModule velocities.
     */
    // public void setModuleVelocities(SwerveModuleVelocity[] desiredVelocities) {
    //   var velocities = SwerveDriveKinematics.desaturateWheelVelocities(
    //       desiredVelocities, config.maxVelocityMetersPerSec());
    //   frontLeft.setDesiredVelocity(velocities[0]);
    //   frontRight.setDesiredVelocity(velocities[1]);
    //   rearLeft.setDesiredVelocity(velocities[2]);
    //   rearRight.setDesiredVelocity(velocities[3]);
    // }

    /** Resets the drive encoders to currently read a position of 0. */
    public void resetEncoders() {
        frontLeft.resetEncoders();
        rearLeft.resetEncoders();
        frontRight.resetEncoders();
        rearRight.resetEncoders();
        lastModulePositions = getModulePositions();
        odometry.resetPosition(rawGyroRotation, lastModulePositions, getPose());
    }

    /**
     * Makes the direction the robot faces right now the new "forward" (0 degrees). Keeps the
     * robot's x/y position. Works the same whether the gyro is connected or the heading is being
     * estimated from the wheels, because it resets the pose instead of the gyro (same as 6328).
     */
    // public void zeroHeading() {
    //   resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.ZERO));
    // }

    /**
     * Returns the heading of the robot.
     *
     * @return the robot's heading in degrees, from -180 to 180
     */
    public double getHeading() {
        return getRotation().getDegrees();
    }

    /**
     * Returns the turn rate of the robot.
     *
     * @return The turn rate of the robot, in degrees per second
     */
    // public double getTurnRate() {
    //   return Units.radiansToDegrees(yawRateRadPerSec);
    // }
}
