# Drive Simulation Code Review: Round 2

**Branch:** `with-drive` (uncommitted work on top of `8d5a94f`)
**Scope:** `src/main/java/first/robot/subsystems/drive/`, plus the drive parts of `BuildSubsystem`, `RobotContainer`, and `Constants`.
**Date:** 2027-01-01
**Previous review:** [DRIVE_SIM_REVIEW.md](DRIVE_SIM_REVIEW.md)

---

## Summary

The big problems from round 1 are fixed:
- The sim robot drives.
- The units are consistent.
- The heading works in sim through the wheel-based fallback.
- The module code follows the main repo's `SwerveModule` → `SwerveModuleIO` layering.

What's left is mostly smaller correctness issues, leftover constants, and cleanup. One new bug stands out: **the simulated motors keep running after the robot is disabled** (N1).

| # | Severity | Issue | Location |
|---|---|---|---|
| N1 | ~~High~~ **Fixed** | Sim motors keep driving after the robot is disabled | [SwerveModuleIOSim.java:108-123](src/main/java/first/robot/subsystems/drive/SwerveModuleIOSim.java#L108-L123) |
| N2 | ~~Medium~~ **Fixed** | `resetEncoders()` corrupts odometry and the fallback heading | [Drive.java:222-227](src/main/java/first/robot/subsystems/drive/Drive.java#L222-L227) |
| N3 | ~~Medium~~ **Fixed** | Field-relative driving and the pose can disagree on heading | [Drive.java:160-162, 184-185, 230-233](src/main/java/first/robot/subsystems/drive/Drive.java#L184-L185) |
| N4 | ~~Medium~~ **Fixed** | Two `DriveConstants` classes; the sim and real robot get the gear ratio from different places | `drive/DriveConstants.java`, `Constants.java` |
| N5 | ~~Low~~ **Fixed** | NEO free speed used for the Vortex drive motor, so the SPARK feedforward is about 20% high | [Constants.java:86](src/main/java/first/robot/Constants.java#L86) |
| N6 | Low | Turn moment of inertia too high, so module turning in sim is slow | [DriveConstants.java:29](src/main/java/first/robot/subsystems/drive/DriveConstants.java#L29) |
| N7 | Low | A misleading comment and a misleading Javadoc | `SwerveModule.java:60-63`, `Drive.java:165-176` |
| N8 | Low | Dead code and unused constants | see list |
| N9 | Low | Magic numbers in `SwerveModuleConfig` | [SwerveModuleConfig.java:24-40](src/main/java/first/robot/subsystems/drive/SwerveModuleConfig.java#L24-L40) |
| N10 | Low | Gyro reconnect can cause a heading jump | [Drive.java:109-125](src/main/java/first/robot/subsystems/drive/Drive.java#L109-L125) |
| N11 | Info | Design notes: config shape, sim fidelity, timestep, GradleRIO version | see below |

---

## Status of round-1 items

| # | Round-1 issue | Status |
|---|---|---|
| 1 | `updateInputs()` never called | **Fixed.** `Drive.periodic()` calls `SwerveModule.updateStates()` first, before odometry. |
| 2 | Closed-loop flags never set | **Fixed.** Flags removed; the sim PID always runs. |
| 3 | Sim gyro never turns | **Fixed.** Wheel-based heading fallback when the gyro reports disconnected. |
| 4 | Drive velocity units mismatch | **Fixed.** Wheel rad/s end to end, with feedforward. |
| 5 | Drive position/velocity factors | **Fixed.** Wheel radians × wheel radius. |
| 6 | Turn angle units | **Fixed.** Radians end to end. |
| 7 | `resetEncoders()` reset the wrong motor | **Fixed.** Resets the drive distance. |
| 8 | Two `DriveConstants` classes | **Open.** See N4. |
| 9 | `Drive` hard-codes sim modules | **Fixed.** `BuildSubsystem.buildDrive()`. |
| 10 | `ModuleIO` bypassed, logic duplicated | **Fixed.** `SwerveModule` holds the shared logic. |
| 11 | Sim timestep hard-coded | **Partly fixed.** Now a named constant, but not tied to the robot period (N11). |
| 12 | Dead code | **Partly fixed.** See N8. |
| 13 | Smaller smells | Telemetry names and per-loop array building are **fixed**. Vortex free speed (N5), turn inertia (N6), and magic numbers (N9) are **open**. |

---

## High

### N1. Sim motors keep driving after the robot is disabled

On a real robot, SystemCore cuts motor output when the robot is disabled. `SwerveModuleIOSim.updateStates()` ignores that:
- It applies `driveFFVolts + PID` every loop, and `Drive.periodic()` keeps running while disabled.
- Disabling cancels the drive command, but the **last setpoints stay in place**.

**Scenario:** drive forward in sim at full speed and click Disable. The sim robot keeps moving at about 4.8 m/s across the field. The real robot would coast to a stop. (Found by reading the code, not by running it.)

**Fix:** in `updateStates()`, apply 0 V while disabled. In WPILib 2027 the check is `RobotState.isDisabled()` (package `org.wpilib.driverstation`):

```java
if (RobotState.isDisabled()) {
    // Real motor controllers output nothing when disabled; match that.
    driveAppliedVolts = 0.0;
    turnAppliedVolts = 0.0;
    driveController.reset();
    turnController.reset();
} else {
    driveAppliedVolts = driveFFVolts + driveController.calculate(driveSim.getAngularVelocity());
    turnAppliedVolts = turnController.calculate(turnSim.getAngularPosition());
}
```

The arm, elevator, and flywheel sims don't have this problem. They drive REV's `SparkSim`, which already respects disable.

---

## Medium

### N2. `resetEncoders()` corrupts odometry and the fallback heading

`Drive.resetEncoders()` sets every module's drive distance to 0, but it doesn't tell the odometry or the heading fallback:
- **Odometry** sees a sudden jump of minus several meters in one loop, so **the pose jumps backward**.
- **Fallback heading** (always active in sim): `toTwist2d(m_lastModulePositions, modulePositions)` gets the same jump. If the modules aren't all pointing the same way, that turns into a **random heading jump**.

Nothing calls `resetEncoders()` yet, so this is a trap waiting for the first person who binds it to a button.

**Fix:** after resetting the modules, re-sync both:

```java
m_lastModulePositions = getModulePositions();
m_odometry.resetPosition(m_rawGyroRotation, m_lastModulePositions, getPose());
```

Or delete `resetEncoders()` from `Drive`. `resetOdometry(pose)` covers the real need.

### N3. Field-relative driving and the pose can disagree on heading

There are two "which way am I facing" values:
- **`m_rawGyroRotation`**: raw gyro, or the wheel estimate. Used by field-relative driving ([Drive.java:185](src/main/java/first/robot/subsystems/drive/Drive.java#L185)) and `getHeading()`.
- **`getPose().getRotation()`**: raw gyro plus the offset odometry stores when `resetOdometry(pose)` is called.

They only match until someone calls `resetOdometry()` with a nonzero rotation, for example to start an auto facing the red alliance wall. After that, the pose says 180° but field-relative driving still uses the raw 0°, so "forward" on the stick goes the wrong way.

`zeroHeading()` has the reverse problem. It zeroes the gyro and `m_rawGyroRotation` but doesn't tell odometry. The main repo has the same issue, which is why it has `resetOdometryAfterGyro()`.

**Fix:** pick one source of truth. The simplest choice, which 6328 also uses:
- Field-relative driving and `getHeading()` use `getPose().getRotation()`.
- `zeroHeading()` becomes `resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.ZERO))`.

`m_rawGyroRotation` then only feeds odometry.

### N4. Two `DriveConstants` classes; the sim and real robot get the gear ratio from different places (round-1 #8)

| Used by | Drive gear ratio from | Wheel size from |
|---|---|---|
| `SwerveModuleIOSpark` (real) | `ModuleConstants.kDrivingMotorReduction`, computed from `kDrivingMotorPinionTeeth` | `ModuleConstants.kWheelDiameterMeters` |
| `SwerveModuleIOSim` | `drive/DriveConstants.driveMotorReduction`, hard-coded to the 14T pinion | `ModuleConstants.kWheelDiameterMeters` |

If someone changes the pinion to 13T in `ModuleConstants`, the real robot follows but the sim stays geared for 14T. The sim then no longer matches the robot, and nothing warns you.

The name clash also hasn't gone away:
- `Drive.java` and `GyroIOOnboardIMU.java` import `first.robot.Constants.DriveConstants`, which hides the same-package `drive/DriveConstants`.
- `SwerveModuleIOSim` and `GyroIOPigeon2` use the package one.
- `drive/DriveConstants` still has a 26.5 in track width, while the kinematics use 22.5 in.

**Fix (simplest):**
1. In `SwerveModuleIOSim`, use `ModuleConstants.kDrivingMotorReduction` instead of `driveMotorReduction`.
2. Move the few sim-only values still used into `Constants.ModuleConstants` or a small `SwerveSimConstants`: `driveMomentOfInertia`, `turnMomentOfInertia`, `turnMotorReduction`, `driveSimP/D/Ks/Kv`, `turnSimP/D`.
3. Delete `drive/DriveConstants.java`. After step 2, the only other user is `GyroIOPigeon2` (`pigeonCanId`, `odometryFrequency`); move those two values too.

---

## Low

### N5. NEO free speed used for the Vortex drive motor (round-1 #13)

`ModuleConstants.kDrivingMotorFreeSpeedRps = NeoMotorConstants.kFreeSpeedRpm / 60`. `kFreeSpeedRpm` is 5676 RPM, the NEO's free speed, but the drive motor is a Vortex, which runs about 6784 RPM free. This affects two things:
- `SwerveModuleConfig.alpha()` computes the SPARK velocity kV as `12 / 5676` V per RPM. The correct Vortex value is `12 / 6784`, so the real robot's feedforward is **about 20% too high**. It will overshoot the commanded speed until the PID pulls it back (and drive kP is 0).
- `kDriveWheelFreeSpeedRps` is wrong by the same ratio.

This is real-robot only; the sim uses `DCMotor.getNeoVortex(1)` and is correct. **Fix:** add a `VortexMotorConstants.kFreeSpeedRpm = 6784` and use it for the drive motor.

### N6. Turn moment of inertia too high (round-1 #13)

`turnMomentOfInertia = 0.025 kg·m²`, while a MAXSwerve azimuth is closer to 0.004. In the throwaway test from the last round, the robot kept turning about 10° after the spin command went to zero, probably because the modules were slow to swing back to straight. Try about 0.004 and see whether the drift goes away before tuning `turnSimP`.

### N7. A misleading comment and a misleading Javadoc (both mine)

- **[SwerveModule.java:60-63](src/main/java/first/robot/subsystems/drive/SwerveModule.java#L60-L63)** says the target angle is set "so the module does not move at enable". `desiredVelocity` is telemetry only; nothing is sent to the IO. Reword it to: *"Start the logged target at the current angle so the dashboard doesn't show a fake error before the first command."*
- **[Drive.java:165-176](src/main/java/first/robot/subsystems/drive/Drive.java#L165-L176)**: the `drive()` Javadoc calls `xVelocity`, `yVelocity`, and `rot` "velocity", but they are **fractions from -1 to 1**. The method multiplies them by `kMaxVelocityMetersPerSecond` and `kMaxAngularVelocity`. Given the focus on units, the Javadoc should say "fraction of max speed (-1 to 1)".

### N8. Dead code and unused constants (round-1 #12)

- **`drive/DriveConstants.java`:** most fields are unused. This goes away with N4.
- **`GyroIO.GyroIOStates`:** `odometryYawTimestamps` and `odometryYawPositions` are 6328 high-frequency odometry fields that nothing fills or reads.
- **`GyroIOPigeon2`:** lines 29-30 are commented-out queue fields. The class itself is unused; keep it only if a Pigeon is planned.
- **`Constants.DriveConstants`:** `kFrontLeftBusId` … `kRearRightBusId` are unused. `SwerveModuleConfig.alpha()` hard-codes `CANPort.CAN_S0`; either pass the bus through or delete the constants.
- **Unused `Drive` methods:** `setX()`, `setModuleVelocities()`, `resetEncoders()`, `zeroHeading()`, `getTurnRate()`, `resetOdometry()`, and `SwerveModule.getVelocity()` have no callers. They're fine to keep as public API (path following will need `getVelocity()`), but `resetEncoders()` should be fixed or deleted first (N2).

### N9. Magic numbers in `SwerveModuleConfig` (round-1 #13)

`SwerveModuleConfig.alpha()` hard-codes:
- current limits of 50 A and 20 A,
- 12 V nominal voltage,
- PID gains (0 and 1).

`drive/DriveConstants` separately has `driveMotorCurrentLimit = 50` and `turnMotorCurrentLimit = 20`. Keep one copy, preferably as named constants near the config.

### N10. Gyro reconnect can cause a heading jump

If the gyro goes from disconnected back to connected, `m_rawGyroRotation` snaps to the gyro's value. After a brownout the gyro may have reset to 0, so the pose heading jumps. This doesn't matter with `GyroIOOnboardIMU`, which always reports connected, but it will matter with a Pigeon. The fix (when reconnecting, set the gyro's yaw to the current estimate) is described in [GYRO_FALLBACK_ISSUE.md](GYRO_FALLBACK_ISSUE.md) step 4.

---

## Info: design notes

- **Config shape:** `SwerveModuleConfig.alpha(driveId, turnId, offset)` takes the per-module values as parameters, so it doesn't actually hold alpha's values the way `ArmConfig.alpha()` does. When beta gets different offsets or IDs, there is no obvious place to put them. One option is `SwerveModuleConfig.alphaFrontLeft()` etc., or a `DriveConfig.alpha()` that returns all four.
- **Sim fidelity:** each wheel is its own `DCMotorSim` with no chassis linking them. Robot motion comes from the wheel positions, so the wheels never slip and the pose is always perfect. That's fine for checking code paths and units, but it can't show drift, pushing, or the benefit of vision. A physics library like maple-sim would be needed for that.
- **Timestep (round-1 #11):** `SwerveModuleIOSim.LOOP_PERIOD_SECONDS = 0.02` is separate from `Robot.getPeriod()`. It's fine while the loop stays at 20 ms.
- **GradleRIO version:** `build.gradle` uses `2027.0.0-alpha-8`, while `.wpilib/wpilib_preferences.json` says `2027_alpha7`.

## Crash check

No new crash risks found:
- The `Drive` constructor null-checks its inputs.
- The yaw-rate divide is guarded.
- Module arrays are always 4 long, so `toTwist2d` can't get mismatched lengths.
- `setDesiredVelocity(null)` is ignored.

## Suggested order

1. N1 (disable): small and self-contained.
2. N2 and N3 (heading/odometry consistency): decide on one heading source first.
3. N4 (one constants class), which also removes most of N8 and N9.
4. N5 and N6 (constant values).
5. N7 and the rest of the cleanup.
