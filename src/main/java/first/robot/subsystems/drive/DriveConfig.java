package first.robot.subsystems.drive;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.util.Units;

/**
 * Everything about the drivetrain that can differ between robots. Module order everywhere: front
 * left, front right, rear left, rear right.
 */
public record DriveConfig(
        double maxVelocityMetersPerSec, // Allowed top speed (not the robot's capable top speed)
        double maxAngularVelocityRadPerSec, // Allowed top rotation rate
        double trackWidthMeters, // Distance between centers of the right and left wheels
        double wheelBaseMeters, // Distance between centers of the front and back wheels
        boolean gyroReversed, // true if the gyro is mounted reversed
        SwerveModuleConfig frontLeft,
        SwerveModuleConfig frontRight,
        SwerveModuleConfig rearLeft,
        SwerveModuleConfig rearRight) {

    /** Kinematics built from the track width and wheel base. */
    public SwerveDriveKinematics kinematics() {
        return new SwerveDriveKinematics(
                new Translation2d(wheelBaseMeters / 2, trackWidthMeters / 2),
                new Translation2d(wheelBaseMeters / 2, -trackWidthMeters / 2),
                new Translation2d(-wheelBaseMeters / 2, trackWidthMeters / 2),
                new Translation2d(-wheelBaseMeters / 2, -trackWidthMeters / 2));
    }

    public static DriveConfig alpha() {
        return new DriveConfig(
                4.8,
                2 * Math.PI,
                Units.inchesToMeters(22.5),
                Units.inchesToMeters(22.5),
                false,
                // driveCanId, turnCanId, chassis angular offset (radians)
                SwerveModuleConfig.alpha(41, 42, -Math.PI / 2),
                SwerveModuleConfig.alpha(31, 32, 0.0),
                SwerveModuleConfig.alpha(21, 22, Math.PI),
                SwerveModuleConfig.alpha(11, 12, Math.PI / 2));
    }

    public static DriveConfig beta() {
        // TODO: beta has no drive config of its own yet, so it uses alpha's.
        return alpha();
    }
}
