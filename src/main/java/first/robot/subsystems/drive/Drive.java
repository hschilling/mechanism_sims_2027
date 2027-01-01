// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.drive;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.framework.RobotBase;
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

public class Drive extends SubsystemBase {
  // Create MAXSwerveModules
  private final ModuleIOSim m_frontLeft = new ModuleIOSim(
      ModuleConfig.alpha(DriveConstants.kFrontLeftDrivingCanId,
          DriveConstants.kFrontLeftTurningCanId,
          DriveConstants.kFrontLeftChassisAngularOffset));

  private final ModuleIOSim m_frontRight = new ModuleIOSim(
      ModuleConfig.alpha(DriveConstants.kFrontRightDrivingCanId,
          DriveConstants.kFrontRightTurningCanId,
          DriveConstants.kFrontRightChassisAngularOffset));

  private final ModuleIOSim m_rearLeft = new ModuleIOSim(
      ModuleConfig.alpha(DriveConstants.kRearLeftDrivingCanId,
          DriveConstants.kRearLeftTurningCanId,
          DriveConstants.kRearLeftChassisAngularOffset));

  private final ModuleIOSim m_rearRight = new ModuleIOSim(
      ModuleConfig.alpha(DriveConstants.kRearRightDrivingCanId,
          DriveConstants.kRearRightTurningCanId,
          DriveConstants.kRearRightChassisAngularOffset));

  // private final ModuleIOSpark m_frontLeft = new ModuleIOSpark(
  // ModuleConfig.alpha(DriveConstants.kFrontLeftDrivingCanId,
  // DriveConstants.kFrontLeftTurningCanId,
  // DriveConstants.kFrontLeftChassisAngularOffset));

  // private final ModuleIOSpark m_frontRight = new ModuleIOSpark(
  // ModuleConfig.alpha(DriveConstants.kFrontRightDrivingCanId,
  // DriveConstants.kFrontRightTurningCanId,
  // DriveConstants.kFrontRightChassisAngularOffset));

  // private final ModuleIOSpark m_rearLeft = new ModuleIOSpark(
  // ModuleConfig.alpha(DriveConstants.kRearLeftDrivingCanId,
  // DriveConstants.kRearLeftTurningCanId,
  // DriveConstants.kRearLeftChassisAngularOffset));

  // private final ModuleIOSpark m_rearRight = new ModuleIOSpark(
  // ModuleConfig.alpha(DriveConstants.kRearRightDrivingCanId,
  // DriveConstants.kRearRightTurningCanId,
  // DriveConstants.kRearRightChassisAngularOffset));

  // The gyro. In sim there is no gyro, so we use an empty GyroIO. It reports
  // connected = false, and periodic() estimates the heading from the modules.
  private final GyroIO m_gyroIO = RobotBase.isSimulation() ? new GyroIO() {} : new GyroIOOnboardIMU();
  private final GyroIO.GyroIOInputs m_gyroInputs = new GyroIO.GyroIOInputs();

  // Heading used by odometry and field-relative driving. Comes from the gyro
  // when it is connected, otherwise estimated from module movement.
  private Rotation2d m_rawGyroRotation = Rotation2d.ZERO;
  private double m_yawRateRadPerSec = 0.0;
  private SwerveModulePosition[] m_lastModulePositions = getModulePositions();
  private double m_lastTimestamp = Timer.getTimestamp();

  // Odometry class for tracking robot pose
  private final SwerveDriveOdometry m_odometry = new SwerveDriveOdometry(
      DriveConstants.kDriveKinematics,
      m_rawGyroRotation,
      getModulePositions());

  private final Field2d field2d = new Field2d();

  /** Creates a new DriveSubsystem. */
  public Drive() {
    m_gyroIO.resetYaw();

    // Usage reporting for MAXSwerve template
    HAL.reportUsage("RobotDrive", "REV_MaxSwerve");

    Telemetry.log("field2d", field2d);

  }

  @Override
  public void periodic() {

    m_frontLeft.periodic();
    m_frontRight.periodic();
    m_rearLeft.periodic();
    m_rearRight.periodic();

    // Update gyro angle
    m_gyroIO.updateInputs(m_gyroInputs);
    SwerveModulePosition[] modulePositions = getModulePositions();
    double now = Timer.getTimestamp();
    double dt = now - m_lastTimestamp;

    if (m_gyroInputs.connected) {
      // Use the real gyro angle
      m_rawGyroRotation = m_gyroInputs.yawPosition;
      m_yawRateRadPerSec = m_gyroInputs.yawVelocityRadPerSec;
    } else {
      // No gyro (sim, or gyro failed): use the angle change from the kinematics
      // and the module position changes since the last loop
      Twist2d twist = DriveConstants.kDriveKinematics.toTwist2d(m_lastModulePositions, modulePositions);
      m_rawGyroRotation = m_rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      m_yawRateRadPerSec = (dt > 1e-6) ? twist.dtheta / dt : 0.0;
    }
    m_lastModulePositions = modulePositions;
    m_lastTimestamp = now;

    // Update the odometry in the periodic block
    m_odometry.update(m_rawGyroRotation, modulePositions);
    field2d.setRobotPose(getPose());

    Telemetry.log("Drive/GyroConnected", m_gyroInputs.connected);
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
