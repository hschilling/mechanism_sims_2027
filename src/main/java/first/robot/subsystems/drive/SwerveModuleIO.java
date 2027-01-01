package first.robot.subsystems.drive;

/**
 * Hardware layer for ONE swerve module (one drive motor + one turn motor).
 *
 * <h2>How the module code is layered</h2>
 *
 * <pre>
 *   Drive                    - the subsystem; owns 4 SwerveModules, odometry, gyro
 *     SwerveModule           - math shared by sim and real: chassis offset,
 *                              optimize, cosine scaling, telemetry
 *       SwerveModuleIO       - THIS interface: "talk to the motors"
 *         SwerveModuleIOSpark  real robot (SPARK Flex drive, SPARK MAX turn)
 *         SwerveModuleIOSparkSim  sim: real SPARK code in REV's SPARK simulator
 *         SwerveModuleIOWpilibSim sim: WPILib-only physics and PID
 *         (pick a sim with SwerveSimConstants.kUseRevSparkSim)
 * </pre>
 *
 * This is the same pattern as SwerveModule / SwerveModuleIO in the team's
 * main 2027 repo (frc2399/2027-season).
 *
 * <h2>Rule for implementations: keep them thin</h2>
 * An IO class only converts between SI units and whatever the hardware (or
 * sim) uses, and runs the motors. No swerve math (no chassis offsets, no
 * optimize) goes here; that belongs in {@link SwerveModule}, so sim and real
 * always behave the same.
 *
 * <h2>Units: every method uses these SI units</h2>
 * <ul>
 * <li>drive distance: meters of wheel travel</li>
 * <li>drive speed: meters per second (m/s)</li>
 * <li>turn angle: radians, RAW encoder frame, i.e. NOT corrected by the
 * chassis angular offset. {@link SwerveModule} applies the offset.</li>
 * <li>voltage: volts, current: amps</li>
 * </ul>
 * Each implementation does its own conversion. For example, SwerveModuleIOSpark
 * turns motor RPM into m/s and SwerveModuleIOWpilibSim turns wheel rad/s into m/s.
 */
public interface SwerveModuleIO {

    /** Latest readings from the module, filled in by {@link #updateStates}. */
    public static class SwerveModuleIOStates {
        public double drivePositionMeters = 0.0;
        public double driveVelocityMetersPerSec = 0.0;
        public double driveAppliedVolts = 0.0;
        public double driveCurrentAmps = 0.0;

        /** Raw turn angle in radians (no chassis offset applied). */
        public double turnAngleRad = 0.0;
        public double turnAppliedVolts = 0.0;
        public double turnCurrentAmps = 0.0;
    }

    /**
     * Called once per loop. Reads the sensors into {@code states}. The sim
     * implementation also steps its physics here, so this MUST be called every
     * loop or the simulated robot will not move.
     */
    public void updateStates(SwerveModuleIOStates states);

    /** @return drive distance in meters */
    public double getDriveEncoderPosition();

    /** @return drive speed in m/s */
    public double getDriveEncoderSpeedMPS();

    /** @return raw turn angle in radians (no chassis offset applied) */
    public double getTurnEncoderPosition();

    /** Sets the drive distance reading, in meters (usually 0). */
    public void setDriveEncoderPosition(double positionMeters);

    /** Runs the drive motor closed loop at this speed, in m/s. */
    public void setDesiredDriveSpeedMPS(double speedMetersPerSec);

    /** Runs the turn motor closed loop to this raw angle, in radians. */
    public void setDesiredTurnAngle(double angleRad);

    /**
     * @return angle, in radians, between the module's encoder zero and the
     *         chassis forward direction. Comes from SwerveModuleConfig.
     */
    public double getChassisAngularOffset();
}
