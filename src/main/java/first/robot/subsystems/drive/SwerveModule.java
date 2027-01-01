package first.robot.subsystems.drive;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.Units;
import org.wpilib.telemetry.Telemetry;

import first.robot.subsystems.drive.SwerveModuleIO.SwerveModuleIOStates;

/**
 * One swerve module. This is the layer that sits on top of
 * {@link SwerveModuleIO}. Same name and role as SwerveModule in the team's
 * main 2027 repo.
 *
 * <p>
 * Everything here is the same on the real robot and in simulation:
 * <ul>
 * <li>converting between the RAW encoder angle and the CHASSIS-relative angle
 * (the chassis angular offset)</li>
 * <li>optimizing the target so the module never turns more than 90 degrees</li>
 * <li>cosine scaling of the drive speed while the module is still turning</li>
 * <li>telemetry (same keys for sim and real, so logs can be compared)</li>
 * </ul>
 * The IO below only runs motors, so a fix here applies to both sim and real.
 *
 * <h2>Two angle frames</h2>
 * <ul>
 * <li><b>Raw / encoder frame</b>: what the turn encoder reads. This is what
 * {@link SwerveModuleIO} uses.</li>
 * <li><b>Chassis frame</b>: 0 = robot forward. This is what Drive, kinematics,
 * and odometry use.</li>
 * </ul>
 * {@code chassisAngle = rawAngle - chassisAngularOffset}
 *
 * <p>
 * Units: meters, m/s, radians (Rotation2d stores radians internally).
 */
public class SwerveModule {
    private final SwerveModuleIO io;
    private final SwerveModuleIOStates states = new SwerveModuleIOStates();
    private final String name;
    // Angle between the module's encoder zero and the robot's forward
    // direction, in radians. Comes from SwerveModuleConfig.
    private final double chassisAngularOffsetRad;

    // Last commanded target, CHASSIS frame, before optimize. Kept for
    // telemetry only.
    private SwerveModuleVelocity desiredVelocity = new SwerveModuleVelocity(0.0, Rotation2d.ZERO);

    /**
     * @param io                      the hardware or sim layer for this module
     * @param chassisAngularOffsetRad angle between the module's encoder zero and
     *                                the robot's forward direction, in radians
     *                                (SwerveModuleConfig.chassisAngularOffset())
     * @param name                    short name used for telemetry keys, e.g.
     *                                "FrontLeft"
     */
    public SwerveModule(SwerveModuleIO io, double chassisAngularOffsetRad, String name) {
        this.io = io;
        this.chassisAngularOffsetRad = chassisAngularOffsetRad;
        if (name != null) {
            this.name = name;
        } else {
            this.name = "Unnamed";
        }

        // Start the drive distance at 0 m, then read the sensors once so
        // getPosition() is correct right away (Drive uses it to start odometry
        // before the first periodic() loop).
        io.setDriveEncoderPosition(0.0);
        io.updateStates(states);

        // Start the logged target at the current angle so the dashboard doesn't show a
        // fake error before the first command.
        desiredVelocity.angle = Rotation2d.fromRadians(getChassisAngleRad());
    }

    /**
     * Call once per loop, BEFORE reading positions for odometry. Reads the
     * sensors (and steps the physics in sim), then logs telemetry.
     */
    public void updateStates() {
        io.updateStates(states);

        String prefix = "Drive/SwerveModule/" + name + "/";
        Telemetry.log(prefix + "DrivePositionMeters", states.drivePositionMeters);
        Telemetry.log(prefix + "DriveVelocityMps", states.driveVelocityMetersPerSec);
        Telemetry.log(prefix + "DriveDesiredVelocityMps", desiredVelocity.velocity);
        Telemetry.log(prefix + "DriveAppliedVolts", states.driveAppliedVolts);
        Telemetry.log(prefix + "DriveCurrentAmps", states.driveCurrentAmps);
        // Angles logged in degrees (chassis frame) because they are easier to read
        Telemetry.log(prefix + "TurnAngleDeg", Units.radiansToDegrees(getChassisAngleRad()));
        Telemetry.log(prefix + "TurnDesiredAngleDeg", desiredVelocity.angle.getDegrees());
        Telemetry.log(prefix + "TurnAppliedVolts", states.turnAppliedVolts);
        Telemetry.log(prefix + "TurnCurrentAmps", states.turnCurrentAmps);
    }

    /**
     * SwerveModule angle in the CHASSIS frame, in radians.
     * raw encoder angle (rad) - chassis angular offset (rad).
     */
    private double getChassisAngleRad() {
        return states.turnAngleRad - chassisAngularOffsetRad;
    }

    /**
     * Current speed and direction of the module, from the latest
     * {@link #updateStates()} reading.
     *
     * @return speed in m/s, angle in the CHASSIS frame
     */
    public SwerveModuleVelocity getVelocity() {
        return new SwerveModuleVelocity(
                states.driveVelocityMetersPerSec, // m/s
                Rotation2d.fromRadians(getChassisAngleRad())); // fromRadians expects radians
    }

    /**
     * Current distance and direction of the module, from the latest
     * {@link #updateStates()} reading. Used by odometry.
     *
     * @return distance in meters, angle in the CHASSIS frame
     */
    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(
                states.drivePositionMeters, // meters
                Rotation2d.fromRadians(getChassisAngleRad())); // fromRadians expects radians
    }

    /**
     * Commands the module.
     *
     * @param newDesiredVelocity speed in m/s and angle in the CHASSIS frame (what
     *                           kinematics.toWheelVelocities() returns)
     */
    public void setDesiredVelocity(SwerveModuleVelocity newDesiredVelocity) {
        if (newDesiredVelocity == null) {
            return;
        }

        // 1. Chassis frame -> raw encoder frame: add the chassis angular offset
        // (radians). After this, every angle below is in the RAW encoder frame.
        SwerveModuleVelocity target = new SwerveModuleVelocity(
                newDesiredVelocity.velocity, // m/s, unchanged
                newDesiredVelocity.angle.plus(Rotation2d.fromRadians(chassisAngularOffsetRad)));

        // Where the module is pointing now, raw encoder frame (radians), from
        // this loop's updateStates().
        Rotation2d currentRawAngle = Rotation2d.fromRadians(states.turnAngleRad);

        // 2. optimize(): if the target is more than 90 degrees away, turn to the
        // opposite angle and drive backwards instead.
        // 3. cosineScale(): multiply the speed by cos(angle error), so the wheel
        // does not push sideways while it is still turning toward the target.
        target = target.optimize(currentRawAngle).cosineScale(currentRawAngle);

        // 4. Send to the hardware, in m/s and radians (raw encoder frame).
        io.setDesiredDriveSpeedMPS(target.velocity);
        io.setDesiredTurnAngle(target.angle.getRadians()); // getRadians(): -pi to pi

        desiredVelocity = newDesiredVelocity;
    }

    /** Resets the drive distance to 0 meters. Does not touch the turn angle. */
    public void resetEncoders() {
        io.setDriveEncoderPosition(0.0);
        // Also update the saved reading, so getPosition() returns 0 m right away.
        // Drive.resetEncoders() reads positions immediately after this to re-sync
        // odometry; without this line it would get the old distance until the
        // next updateStates(), and the pose would jump.
        states.drivePositionMeters = 0.0;
    }
}
