package first.robot.subsystems.drive;

import first.robot.subsystems.drive.SwerveModuleIO.SwerveModuleIOStates;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.Units;
import org.wpilib.telemetry.Telemetry;

/**
 * One swerve module. This is the layer that sits on top of {@link SwerveModuleIO}. Same name and
 * role as SwerveModule in the team's main 2027 repo.
 *
 * <p>Everything here is the same on the real robot and in simulation:
 *
 * <ul>
 *   <li>converting between the RAW encoder angle and the CHASSIS-relative angle (the chassis
 *       angular offset)
 *   <li>optimizing the target so the module never turns more than 90 degrees
 *   <li>cosine scaling of the drive speed while the module is still turning
 *   <li>telemetry (same keys for sim and real, so logs can be compared)
 * </ul>
 *
 * The IO below only runs motors, so a fix here applies to both sim and real.
 *
 * <h2>Two angle frames</h2>
 *
 * <ul>
 *   <li><b>Raw / encoder frame</b>: what the turn encoder reads. This is what {@link
 *       SwerveModuleIO} uses.
 *   <li><b>Chassis frame</b>: 0 = robot forward. This is what Drive, kinematics, and odometry use.
 * </ul>
 *
 * {@code chassisAngle = rawAngle - chassisAngularOffsetRadians}
 *
 * <p>Units: meters, m/s, radians (Rotation2d stores radians internally).
 */
public class SwerveModule {
    private final SwerveModuleIO io;
    private final SwerveModuleIOStates states = new SwerveModuleIOStates();
    // Start of every telemetry key for this module, e.g. "Drive/SwerveModule/FrontLeft/"
    private final String logPrefix;
    // Angle between the module's encoder zero and the robot's forward
    // direction, in radians. Comes from SwerveModuleConfig.
    private final double chassisAngularOffsetRadians;

    // Last commanded target, CHASSIS frame, before optimize. Kept for
    // telemetry only.
    private SwerveModuleVelocity desiredVelocity;

    /**
     * @param io the hardware or sim layer for this module
     * @param chassisAngularOffsetRadians angle between the module's encoder zero and the robot's
     *     forward direction, in radians (SwerveModuleConfig.chassisAngularOffsetRadians())
     * @param name short name used for telemetry keys, e.g. "FrontLeft"
     */
    public SwerveModule(SwerveModuleIO io, double chassisAngularOffsetRadians, String name) {
        this.io = io;
        this.chassisAngularOffsetRadians = chassisAngularOffsetRadians;
        if (name != null) {
            logPrefix = "Drive/SwerveModule/" + name + "/";
        } else {
            logPrefix = "Drive/SwerveModule/Unnamed/";
        }

        // Read the sensors once so getPosition() is correct right away (Drive uses it
        // to start odometry before the first periodic() loop). The IO already zeroed
        // the drive distance in its constructor.
        io.updateStates(states);

        // Start the logged target at the current angle so the dashboard doesn't show a
        // fake error before the first command.
        desiredVelocity =
                new SwerveModuleVelocity(0.0, Rotation2d.fromRadians(getChassisAngleRadians()));
    }

    /**
     * Call once per loop, BEFORE reading positions for odometry. Reads the sensors (and steps the
     * physics in sim), then logs telemetry.
     */
    public void updateStates() {
        io.updateStates(states);

        Telemetry.log(logPrefix + "DrivePositionMeters", states.drivePositionMeters);
        Telemetry.log(logPrefix + "DriveVelocityMetersPerSec", states.driveVelocityMetersPerSec);
        Telemetry.log(logPrefix + "DriveDesiredVelocityMetersPerSec", desiredVelocity.velocity);
        Telemetry.log(logPrefix + "DriveAppliedVolts", states.driveAppliedVolts);
        Telemetry.log(logPrefix + "DriveCurrentAmps", states.driveCurrentAmps);
        // Angles logged in degrees (chassis frame) because they are easier to read
        Telemetry.log(
                logPrefix + "TurnAngleDegrees", Units.radiansToDegrees(getChassisAngleRadians()));
        Telemetry.log(logPrefix + "TurnDesiredAngleDegrees", desiredVelocity.angle.getDegrees());
        Telemetry.log(logPrefix + "TurnAppliedVolts", states.turnAppliedVolts);
        Telemetry.log(logPrefix + "TurnCurrentAmps", states.turnCurrentAmps);
    }

    /**
     * SwerveModule angle in the CHASSIS frame, in radians. raw encoder angle (rad) - chassis
     * angular offset (rad).
     */
    private double getChassisAngleRadians() {
        return states.turnPositionRadians - chassisAngularOffsetRadians;
    }

    /**
     * Current distance and direction of the module, from the latest {@link #updateStates()}
     * reading. Used by odometry.
     *
     * @return distance in meters, angle in the CHASSIS frame
     */
    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(
                states.drivePositionMeters, // meters
                Rotation2d.fromRadians(getChassisAngleRadians())); // fromRadians expects radians
    }

    /**
     * Commands the module.
     *
     * @param newDesiredVelocity speed in m/s and angle in the CHASSIS frame (what
     *     kinematics.toWheelVelocities() returns)
     */
    public void setDesiredVelocity(SwerveModuleVelocity newDesiredVelocity) {
        if (newDesiredVelocity == null) {
            return;
        }

        // 1. Chassis frame -> raw encoder frame: add the chassis angular offset
        // (radians). After this, every angle below is in the RAW encoder frame.
        SwerveModuleVelocity target =
                new SwerveModuleVelocity(
                        newDesiredVelocity.velocity, // m/s, unchanged
                        newDesiredVelocity.angle.plus(
                                Rotation2d.fromRadians(chassisAngularOffsetRadians)));

        // Where the module is pointing now, raw encoder frame (radians), from
        // this loop's updateStates().
        Rotation2d currentRawAngle = Rotation2d.fromRadians(states.turnPositionRadians);

        // 2. optimize(): if the target is more than 90 degrees away, turn to the
        // opposite angle and drive backwards instead.
        // 3. cosineScale(): multiply the speed by cos(angle error), so the wheel
        // does not push sideways while it is still turning toward the target.
        target = target.optimize(currentRawAngle).cosineScale(currentRawAngle);

        // 4. Send to the hardware, in m/s and radians (raw encoder frame).
        io.setDriveVelocityMetersPerSec(target.velocity);
        io.setTurnPositionRadians(target.angle.getRadians()); // getRadians(): -pi to pi

        desiredVelocity = newDesiredVelocity;
    }
}
