package first.robot.subsystems.drive;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.Units;
import org.wpilib.telemetry.Telemetry;

import first.robot.subsystems.drive.ModuleIO.ModuleIOStates;

/**
 * One swerve module. This is the layer that sits on top of {@link ModuleIO}.
 * The main 2027 repo calls this class SwerveModule.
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
 * {@link ModuleIO} uses.</li>
 * <li><b>Chassis frame</b>: 0 = robot forward. This is what Drive, kinematics,
 * and odometry use.</li>
 * </ul>
 * {@code chassisAngle = rawAngle - chassisAngularOffset}
 *
 * <p>
 * Units: meters, m/s, radians (Rotation2d stores radians internally).
 *
 * <p>
 * Note: {@code java.lang.Module} also exists. Inside this package,
 * {@code Module} means this class. Other packages must
 * {@code import first.robot.subsystems.drive.Module;} explicitly.
 */
public class Module {
    private final ModuleIO io;
    private final ModuleIOStates states = new ModuleIOStates();
    private final String name;

    // Last commanded target, CHASSIS frame, before optimize. Kept for
    // telemetry only.
    private SwerveModuleVelocity desiredVelocity = new SwerveModuleVelocity(0.0, Rotation2d.ZERO);

    /**
     * @param io   the hardware or sim layer for this module
     * @param name short name used for telemetry keys, e.g. "FrontLeft"
     */
    public Module(ModuleIO io, String name) {
        this.io = io;
        this.name = (name != null) ? name : "Unnamed";

        // Start with the drive distance at 0 m and the target angle equal to where
        // the module is pointing now, so the module does not move at enable.
        io.setDriveEncoderPosition(0.0);
        desiredVelocity.angle = Rotation2d.fromRadians(getChassisAngleRad());
    }

    /**
     * Call once per loop, BEFORE reading positions for odometry. Reads the
     * sensors (and steps the physics in sim), then logs telemetry.
     */
    public void updateStates() {
        io.updateStates(states);

        String prefix = "Drive/Module/" + name + "/";
        Telemetry.log(prefix + "drivePositionMeters", states.drivePositionMeters);
        Telemetry.log(prefix + "driveVelocityMps", states.driveVelocityMetersPerSec);
        Telemetry.log(prefix + "driveDesiredVelocityMps", desiredVelocity.velocity);
        Telemetry.log(prefix + "driveAppliedVolts", states.driveAppliedVolts);
        Telemetry.log(prefix + "driveCurrentAmps", states.driveCurrentAmps);
        // Angles logged in degrees (chassis frame) because they are easier to read
        Telemetry.log(prefix + "turnAngleDeg", Units.radiansToDegrees(getChassisAngleRad()));
        Telemetry.log(prefix + "turnDesiredAngleDeg", desiredVelocity.angle.getDegrees());
        Telemetry.log(prefix + "turnAppliedVolts", states.turnAppliedVolts);
        Telemetry.log(prefix + "turnCurrentAmps", states.turnCurrentAmps);
    }

    /**
     * Module angle in the CHASSIS frame, in radians.
     * raw encoder angle (rad) - chassis angular offset (rad).
     */
    private double getChassisAngleRad() {
        return io.getTurnEncoderPosition() - io.getChassisAngularOffset();
    }

    /**
     * Current speed and direction of the module.
     *
     * @return speed in m/s, angle in the CHASSIS frame
     */
    public SwerveModuleVelocity getVelocity() {
        return new SwerveModuleVelocity(
                io.getDriveEncoderSpeedMPS(), // m/s
                Rotation2d.fromRadians(getChassisAngleRad())); // fromRadians expects radians
    }

    /**
     * Current distance and direction of the module. Used by odometry.
     *
     * @return distance in meters, angle in the CHASSIS frame
     */
    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(
                io.getDriveEncoderPosition(), // meters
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
                newDesiredVelocity.angle.plus(Rotation2d.fromRadians(io.getChassisAngularOffset())));

        // Where the module is pointing now, raw encoder frame (radians).
        Rotation2d currentRawAngle = Rotation2d.fromRadians(io.getTurnEncoderPosition());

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
    }
}
