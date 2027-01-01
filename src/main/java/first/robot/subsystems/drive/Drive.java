// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.drive;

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
import org.wpilib.math.util.Units;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

import first.robot.Constants.DriveConstants;

/**
 * Swerve drive subsystem.
 *
 * <p>
 * Drive does not know whether it is running on the real robot or in
 * simulation. BuildSubsystem.buildDrive() creates the four
 * {@link SwerveModule}s
 * (each wrapping a SwerveModuleIOSpark or SwerveModuleIOSim) and the
 * {@link GyroIO}, and
 * passes them in. This is the same pattern as DriveSubsystem in the team's
 * main 2027 repo.
 *
 * <pre>
 *   Drive -> SwerveModule (x4) -> SwerveModuleIO
 *                                   (SwerveModuleIOSpark | SwerveModuleIOSim)
 *         -> GyroIO      (GyroIOOnboardIMU | empty GyroIO in sim)
 * </pre>
 *
 * Module order everywhere (arrays, kinematics): front left, front right,
 * rear left, rear right. This must match DriveConstants.kDriveKinematics.
 */
public class Drive extends SubsystemBase {
  private final SwerveModule m_frontLeft;
  private final SwerveModule m_frontRight;
  private final SwerveModule m_rearLeft;
  private final SwerveModule m_rearRight;

  // The gyro. In sim BuildSubsystem passes an empty GyroIO, which reports
  // connected = false, so periodic() estimates the heading from the modules.
  private final GyroIO m_gyroIO;
  private final GyroIO.GyroIOStates m_gyroStates = new GyroIO.GyroIOStates();

  // Heading used by odometry and field-relative driving. Comes from the gyro
  // when it is connected, otherwise estimated from module movement.
  private Rotation2d m_rawGyroRotation = Rotation2d.ZERO;
  private double m_yawRateRadPerSec = 0.0;
  private SwerveModulePosition[] m_lastModulePositions;
  private double m_lastTimestamp;

  // Odometry class for tracking robot pose
  private final SwerveDriveOdometry m_odometry;

  private final Field2d field2d = new Field2d();

  /**
   * Creates the drive subsystem. Use BuildSubsystem.buildDrive() instead of
   * calling this directly.
   */
  public Drive(SwerveModule frontLeft, SwerveModule frontRight, SwerveModule rearLeft, SwerveModule rearRight,
      GyroIO gyroIO) {
    m_frontLeft = Objects.requireNonNull(frontLeft, "frontLeft module is null");
    m_frontRight = Objects.requireNonNull(frontRight, "frontRight module is null");
    m_rearLeft = Objects.requireNonNull(rearLeft, "rearLeft module is null");
    m_rearRight = Objects.requireNonNull(rearRight, "rearRight module is null");
    m_gyroIO = Objects.requireNonNull(gyroIO, "gyroIO is null");

    m_gyroIO.resetYaw();

    m_lastModulePositions = getModulePositions();
    m_lastTimestamp = Timer.getTimestamp();
    m_odometry = new SwerveDriveOdometry(
        DriveConstants.kDriveKinematics,
        m_rawGyroRotation,
        m_lastModulePositions);

    // Usage reporting for MAXSwerve template
    HAL.reportUsage("RobotDrive", "REV_MaxSwerve");

    Telemetry.log("field2d", field2d);
  }

  @Override
  public void periodic() {
    // 1. Update the modules FIRST. This reads the sensors (and steps the
    // physics in sim), so odometry below uses this loop's positions.
    m_frontLeft.updateStates();
    m_frontRight.updateStates();
    m_rearLeft.updateStates();
    m_rearRight.updateStates();

    // 2. Update gyro angle
    m_gyroIO.updateStates(m_gyroStates);
    SwerveModulePosition[] modulePositions = getModulePositions();
    double now = Timer.getTimestamp(); // seconds
    double dt = now - m_lastTimestamp; // seconds

    if (m_gyroStates.connected) {
      // Use the real gyro angle
      m_rawGyroRotation = m_gyroStates.yawPosition;
      m_yawRateRadPerSec = m_gyroStates.yawVelocityRadPerSec;
    } else {
      // No gyro (sim, or gyro failed): use the angle change from the kinematics
      // and the module position changes since the last loop.
      // toTwist2d expects module distances in meters; twist.dtheta is radians.
      Twist2d twist = DriveConstants.kDriveKinematics.toTwist2d(m_lastModulePositions, modulePositions);
      m_rawGyroRotation = m_rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      // rad / seconds = rad/s. Skip the divide if dt is ~0 (avoids divide-by-zero).
      if (dt > 1e-6) {
        m_yawRateRadPerSec = twist.dtheta / dt;
      } else {
        m_yawRateRadPerSec = 0.0;
      }
    }
    m_lastModulePositions = modulePositions;
    m_lastTimestamp = now;

    // 3. Update the odometry (expects a heading and module distances in meters)
    m_odometry.update(m_rawGyroRotation, modulePositions);
    field2d.setRobotPose(getPose());

    Telemetry.log("Drive/GyroConnected", m_gyroStates.connected);
  }

  /** Returns the current positions of the four modules (FL, FR, RL, RR). */
  private SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
        m_frontLeft.getPosition(),
        m_frontRight.getPosition(),
        m_rearLeft.getPosition(),
        m_rearRight.getPosition()
    };
  }

  /**
   * Returns the currently-estimated pose of the robot.
   *
   * @return The pose.
   */
  public Pose2d getPose() {
    return m_odometry.getPose();
  }

  /**
   * Resets the odometry to the specified pose.
   *
   * @param pose The pose to which to set the odometry.
   */
  public void resetOdometry(Pose2d pose) {
    m_odometry.resetPosition(m_rawGyroRotation, getModulePositions(), pose);
  }

  /**
   * Method to drive the robot using joystick info.
   *
   * @param xVelocity     Velocity of the robot in the x direction (forward).
   * @param yVelocity     Velocity of the robot in the y direction (sideways).
   * @param rot           Angular rate of the robot.
   * @param fieldRelative Whether the provided x and y velocities are relative to
   *                      the
   *                      field.
   * @param period        The duration of the timestep the velocities should be
   *                      applied
   *                      for, in seconds.
   */
  public void drive(double xVelocity, double yVelocity, double rot, boolean fieldRelative, double period) {
    // Convert the commanded velocities into the correct units for the drivetrain
    double xVelocityDelivered = xVelocity * DriveConstants.kMaxVelocityMetersPerSecond;
    double yVelocityDelivered = yVelocity * DriveConstants.kMaxVelocityMetersPerSecond;
    double rotDelivered = rot * DriveConstants.kMaxAngularVelocity;
    var chassisVelocities = new ChassisVelocities(xVelocityDelivered, yVelocityDelivered, rotDelivered);
    if (fieldRelative) {
      chassisVelocities = chassisVelocities.toRobotRelative(m_rawGyroRotation);
    }
    chassisVelocities = chassisVelocities.discretize(period);

    var swerveModuleVelocities = SwerveDriveKinematics.desaturateWheelVelocities(
        DriveConstants.kDriveKinematics.toWheelVelocities(chassisVelocities),
        DriveConstants.kMaxVelocityMetersPerSecond);
    m_frontLeft.setDesiredVelocity(swerveModuleVelocities[0]);
    m_frontRight.setDesiredVelocity(swerveModuleVelocities[1]);
    m_rearLeft.setDesiredVelocity(swerveModuleVelocities[2]);
    m_rearRight.setDesiredVelocity(swerveModuleVelocities[3]);
  }

  /**
   * Sets the wheels into an X formation to prevent movement.
   */
  public void setX() {
    m_frontLeft.setDesiredVelocity(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredVelocity(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45)));
    m_rearLeft.setDesiredVelocity(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45)));
    m_rearRight.setDesiredVelocity(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45)));
  }

  /**
   * Sets the swerve module velocities.
   *
   * @param desiredVelocities The desired SwerveModule velocities.
   */
  public void setModuleVelocities(SwerveModuleVelocity[] desiredVelocities) {
    var velocities = SwerveDriveKinematics.desaturateWheelVelocities(
        desiredVelocities, DriveConstants.kMaxVelocityMetersPerSecond);
    m_frontLeft.setDesiredVelocity(velocities[0]);
    m_frontRight.setDesiredVelocity(velocities[1]);
    m_rearLeft.setDesiredVelocity(velocities[2]);
    m_rearRight.setDesiredVelocity(velocities[3]);
  }

  /** Resets the drive encoders to currently read a position of 0. */
  public void resetEncoders() {
    m_frontLeft.resetEncoders();
    m_rearLeft.resetEncoders();
    m_frontRight.resetEncoders();
    m_rearRight.resetEncoders();
    m_lastModulePositions = getModulePositions();
    m_odometry.resetPosition(m_rawGyroRotation, m_lastModulePositions, getPose());

  }

  /** Zeroes the heading of the robot. */
  public void zeroHeading() {
    m_gyroIO.resetYaw();
    m_rawGyroRotation = Rotation2d.ZERO; // also zeroes the estimate when the gyro is out
  }

  /**
   * Returns the heading of the robot.
   *
   * @return the robot's heading in degrees, from -180 to 180
   */
  public double getHeading() {
    return m_rawGyroRotation.getDegrees();
  }

  /**
   * Returns the turn rate of the robot.
   *
   * @return The turn rate of the robot, in degrees per second
   */
  public double getTurnRate() {
    return Units.radiansToDegrees(m_yawRateRadPerSec);
  }
}
