# Drive Simulation Code Review

**Branch:** `with-drive` (commit `ff7b2d5`)
**Scope:** `src/main/java/first/robot/subsystems/drive/` with a focus on the simulation path (`Drive` + `ModuleIOSim`). Also covers the shared constants the sim depends on.
**Date:** 2027-01-01

WPILib API facts below were checked against the local `wpilibj-java` / `wpimath-java` 2027.0.0-alpha-7 source jars:
- `DCMotorSim.getAngularPosition()` / `getAngularVelocity()` return the **output shaft** angle (radians) and speed (rad/s), because the gearing is already in the plant.
- `OnboardIMU.getGyroRateZ()` returns rad/s.
- `OnboardIMUSim.setYaw(rad)` exists.

---

## Summary

The sim drivetrain will not move right now. Three separate problems cause that, and each one alone is enough to stop it:

1. `ModuleIOSim.updateInputs()` is never called, so the motor sims never step.
2. Even if it were called, `driveClosedLoop` / `turnClosedLoop` are never set to `true`, so no voltage is ever applied.
3. The simulated gyro is never updated, so the robot heading is always 0 in sim.

When those are fixed, several **unit mismatches** will show up. The REV template's "SPARK native units" conversions (motor RPM, rotations) got mixed with `DCMotorSim` units (wheel rad, rad/s).

| # | Severity | Issue | Location |
|---|---|---|---|
| 1 | Critical | `updateInputs()` never called; sim never steps | [Drive.java:94-112](src/main/java/first/robot/subsystems/drive/Drive.java#L94-L112) |
| 2 | Critical | Closed-loop flags never set; applied volts stay 0 | [ModuleIOSim.java:36-37, 151-176](src/main/java/first/robot/subsystems/drive/ModuleIOSim.java#L36-L37) |
| 3 | Critical | Sim gyro never updated; heading stuck at 0 | [Drive.java:66](src/main/java/first/robot/subsystems/drive/Drive.java#L66) |
| 4 | High | Drive velocity setpoint (motor RPM) vs. measurement (wheel rad/s): 45× mismatch | [ModuleIOSim.java:71, 170-171](src/main/java/first/robot/subsystems/drive/ModuleIOSim.java#L170-L171) |
| 5 | High | Drive position / velocity conversions wrong for `DCMotorSim` units | [ModuleIOSim.java:125-144](src/main/java/first/robot/subsystems/drive/ModuleIOSim.java#L125-L144) |
| 6 | High | Turn angle units: radians × 2π and setpoint in rotations (the errors cancel by accident) | [ModuleIOSim.java:113-118, 172-173](src/main/java/first/robot/subsystems/drive/ModuleIOSim.java#L113-L118) |
| 7 | High | `resetEncoders()` resets the turn sim, not the drive position | [ModuleIOSim.java:179-181](src/main/java/first/robot/subsystems/drive/ModuleIOSim.java#L179-L181) |
| 8 | Medium | Two `DriveConstants` classes with conflicting values | `Constants.java` vs `drive/DriveConstants.java` |
| 9 | Medium | `Drive` hard-codes `ModuleIOSim`; real/sim switch is by commenting code | [Drive.java:24-63](src/main/java/first/robot/subsystems/drive/Drive.java#L24-L63) |
| 10 | Medium | `ModuleIO` interface exists but is bypassed; module logic duplicated in both IO classes | `ModuleIOSim`, `ModuleIOSpark` |
| 11 | Medium | Sim timestep hard-coded to 0.02 s | [ModuleIOSim.java:84-85](src/main/java/first/robot/subsystems/drive/ModuleIOSim.java#L84-L85) |
| 12 | Low | Dead code, unused fields, unused classes | see section below |
| 13 | Low | Smaller smells (ordering, naming, telemetry, inertia values) | see section below |

---

## Critical

### 1. `ModuleIOSim.updateInputs()` is never called

`updateInputs()` is the only place where `driveSim.setInputVoltage()`, `turnSim.setInputVoltage()`, and `*.update(0.02)` run. A search of the project finds no caller. `Drive.periodic()` calls only `m_frontLeft.periodic()`, which logs telemetry.

**Result:** the `DCMotorSim` state never changes. `getPosition()` always returns the start value, so odometry never moves.

**Fix:** in `Drive.periodic()`, call `updateInputs(inputs)` on each module (keep one `ModuleIOInputs` per module) **before** `m_odometry.update(...)`. If you call it after, odometry lags one loop behind.

### 2. The closed-loop flags are never turned on

```java
private boolean driveClosedLoop = false;
private boolean turnClosedLoop = false;
```

Only the commented-out 6328 methods (`setDriveVelocity`, `setTurnPosition`) set them to `true`. `setDesiredVelocity()` sets the PID setpoints but leaves the flags alone. So in `updateInputs()`:

- `driveClosedLoop == false` → `driveController.reset()` runs and `driveAppliedVolts` stays `0.0`.
- `turnClosedLoop == false` → same for the turn motor.

**Result:** even after fixing #1, both motors get 0 V.

**Fix:** set `driveClosedLoop = true; turnClosedLoop = true;` in `setDesiredVelocity()`. Also compute `driveFFVolts` there (see #4). It is declared but never assigned, so it is always 0.

### 3. The sim gyro never turns

`Drive` uses `OnboardIMU` directly. In simulation nothing writes to it, so `m_gyro.getRotation2d()` is always 0. Two results:

- **Odometry:** `SwerveDriveOdometry` takes heading from the gyro, not from the wheels. The robot on the Field2d will translate but never rotate.
- **Field-relative driving:** `toRobotRelative(m_gyro.getRotation2d())` always uses 0, so field-relative acts like robot-relative.

**Fix (simplest):** in sim, integrate the chassis angular velocity from the module states and push it into the IMU sim:

```java
// in Drive.periodic(), sim only, after module inputs are updated
ChassisVelocities speeds = DriveConstants.kDriveKinematics.toChassisVelocities(moduleVelocities);
m_simYawRad += speeds.omega * period;
OnboardIMUSim.setYaw(m_simYawRad);
OnboardIMUSim.setGyroRateZ(speeds.omega);
```

This needs a working `getVelocity()` on each module (see #5). The cleaner long-term fix is a `GyroIO` with a `GyroIOSim`, which matches the arm/elevator/flywheel IO pattern.

---

## High: units problems

Reference numbers (MAXSwerve, 14T pinion):
`G = (45·22)/(14·15) = 4.714`, wheel radius `r = 0.0381 m`,
`kDrivingEncoderPositionFactor = πd/G = 0.0508 m per motor rotation`,
`kDrivingEncoderVelocityFactor = 0.0508/60 = 0.000846 (m/s) per motor RPM`.

The `ModuleConstants` factors are correct **for a SPARK encoder** (motor rotations, motor RPM). `DCMotorSim` reports **wheel radians** and **wheel rad/s**. `ModuleIOSim` copied the SPARK math without converting units.

### 4. Drive velocity loop: setpoint and measurement use different units

```java
driveController.setSetpoint(velocity.velocity / kDrivingEncoderVelocityFactor); // motor RPM
...
driveController.calculate(driveSim.getAngularVelocity());                       // wheel rad/s
```

At 4.8 m/s the setpoint is **≈5670 (motor RPM)**, but the measurement at that speed is **≈126 (wheel rad/s)**. That is a 45× mismatch. With `driveSimP = 0.05`, the error gives about 277 V, which clamps to ±12 V. The drive acts like bang-bang and never reaches a steady speed.

`driveSimKv = 0.0789` (from 6328) is in **V per wheel rad/s**, so the clean fix is to work in wheel rad/s everywhere:

```java
double wheelRadPerSec = velocity.velocity / wheelRadiusMeters;
driveFFVolts = driveSimKs * Math.signum(wheelRadPerSec) + driveSimKv * wheelRadPerSec;
driveController.setSetpoint(wheelRadPerSec);
```

### 5. Drive position and velocity reads use the wrong factors

```java
driveSim.getAngularPosition() * kDrivingEncoderPositionFactor   // wheel rad × (m / motor rot)
driveSim.getAngularVelocity() * kDrivingEncoderVelocityFactor   // wheel rad/s × (m/s / motor RPM)
```

- Position: reads **1.33× too far** (`0.0508 / 0.0381`). Odometry will overshoot by 33%.
- Velocity: reads **45× too slow**. `getVelocity()` has no callers yet, but it will be needed for the gyro sim (#3) and for any path following.

**Fix:** multiply by the wheel radius: `driveSim.getAngularPosition() * wheelRadiusMeters` and `driveSim.getAngularVelocity() * wheelRadiusMeters`.

### 6. Turn angle: two unit errors that cancel by accident

```java
// getTurningAngle()
return new Rotation2d(turnSim.getAngularPosition()).getRadians() * kTurningEncoderPositionFactor; // rad × 2π
// setDesiredVelocity()
turnController.setSetpoint(velocity.angle.getRadians() / kTurningEncoderPositionFactor);         // rotations
// updateInputs()
turnController.calculate(turnSim.getAngularPosition());                                          // radians
```

The PID drives the sim to a value that is numerically the angle in *rotations*. `getTurningAngle()` then multiplies by 2π, so the reported angle looks right. But:

- The physical sim state is wrong by 2π. A 90° command moves the sim module only 0.25 rad (≈14°), so reported turning looks **about 6× faster** than the real module will be.
- `Rotation2d(...).getRadians()` wraps to [-π, π] **before** the ×2π, so readings can fall outside [-π, π] (up to ±2π²). `Rotation2d.fromRadians` fixes that later, but it hides the bug.
- `enableContinuousInput(-Math.PI, Math.PI)` is in radians, but the setpoint is in rotations [-0.5, 0.5]. The wrap point is wrong.
- `inputs.turnPosition` / `turnVelocityRadPerSec` (true radians) disagree with `getPosition()` (scaled).

**Fix:** in the sim, use radians end to end. `getTurningAngle()` returns `turnSim.getAngularPosition()`, and the setpoint is `velocity.angle.getRadians()`. Remove `kTurningEncoderPositionFactor` from the sim class, since it is only for the SPARK.

### 7. `resetEncoders()` resets the wrong motor

```java
public void resetEncoders() { turnSim.setAngle(0); }
```

`ModuleIOSpark.resetEncoders()` (and the REV template) resets the **drive** encoder. The sim instead snaps the module angle to 0 and leaves the drive distance as it was. The real robot and the sim behave differently. Also, changing the turn angle under an active odometry object causes a pose jump.

**Fix:** `driveSim.setState(0.0, driveSim.getAngularVelocity());` (or `setAngle(0)` on `driveSim`).

---

## Medium: architecture

### 8. Two `DriveConstants` classes with conflicting values

| Value | `first.robot.Constants.DriveConstants` | `first.robot.subsystems.drive.DriveConstants` |
|---|---|---|
| Track width / wheelbase | 22.5 in | 26.5 in |
| Max speed | `kMaxVelocityMetersPerSecond = 4.8` | `maxSpeedMetersPerSec = 4.8` |
| Drive reduction | `ModuleConstants.kDrivingMotorReduction` | `driveMotorReduction` (same math, duplicated) |
| Wheel size | `kWheelDiameterMeters = 0.0762` | `wheelRadiusMeters = 1.5 in` |

`Drive.java` does `import first.robot.Constants.DriveConstants;`, which **shadows** the same-package `DriveConstants`. `ModuleIOSim` static-imports from the *package* class. So `Drive` and `ModuleIOSim` read different constant classes, and it is not obvious from the source. The kinematics (22.5 in) and the sim (no track width used) agree today only because the sim does not use the 26.5 in value.

**Fix:** keep one source. The simplest choice matches the arm/elevator/flywheel pattern: put per-robot values in `ModuleConfig`, and delete or merge the other class.

### 9. `Drive` hard-codes the sim modules

The real modules are commented out and the sim modules are created directly in `Drive`. The arm, elevator, and flywheel all use `BuildSubsystem` + a config record + an IO interface. The drive should use the same approach:

```java
// BuildSubsystem
public Drive buildDrive() {
    ModuleIO[] modules = (robotType == RobotType.SIM)
        ? new ModuleIO[] { new ModuleIOSim(fl), new ModuleIOSim(fr), ... }
        : new ModuleIO[] { new ModuleIOSpark(fl), ... };
    return new Drive(modules, gyroIO);
}
```

As it is now, deploying this branch to a robot would run the **sim** modules on real hardware with no error.

### 10. The `ModuleIO` interface is bypassed, and module logic is duplicated

- `Drive` holds `ModuleIOSim` fields, not `ModuleIO`, so it calls methods that are not on the interface: `getPosition()`, `getVelocity()`, `setDesiredVelocity()`, `resetEncoders()`, `periodic()`.
- All of the interface methods (`setDriveOpenLoop`, `setTurnOpenLoop`, `setDriveVelocity`, `setTurnPosition`) are unused by `Drive`.
- `ModuleIOSpark` says `implements ModuleIO` but implements **none** of its methods. It only inherits the empty defaults.
- The chassis-offset math, `optimize()`, and `cosineScale()` are copied in both `ModuleIOSim` and `ModuleIOSpark`. A fix in one will not reach the other. Issues #4–#7 are examples: the Spark version is correct and the sim version is not.

This is the REV "module does everything" pattern mixed with the 6328 "thin IO layer" pattern. **Recommendation:** pick the 6328 split.
- IO classes only apply voltages or setpoints and fill `ModuleIOInputs` in SI units (wheel rad, rad/s).
- A single `Module` class (or `Drive`) does offsets, optimize, cosine scaling, and meter/radian conversions, and reads only from `inputs`.

Then the sim and real paths cannot drift apart on units.

### 11. Sim timestep is hard-coded

`driveSim.update(0.02)` / `turnSim.update(0.02)` ignores the `period` that `RobotContainer` already passes to `drive()`. If the loop period changes, the physics will run at the wrong speed. Pass the period into the sim (constructor or `updateInputs`) or use a shared constant.

---

## Low: unused code and dead state

**`ModuleIOSim`**
- `m_desiredVelocity`: written, never read.
- `driveFFVolts`: never assigned (always 0).
- `driveClosedLoop` / `turnClosedLoop`: never set true (see #2).
- `getVelocity()`: no callers yet.
- Lines 187–213: commented-out 6328 methods. Lines 101–106: commented-out odometry inputs. Line 26: commented import.
- Builds its own `DCMotor.getNeoVortex(1)` / `getNeo550(1)` even though `DriveConstants.driveGearbox` / `turnGearbox` exist.

**`Drive`**
- `robotPose` field: only used as a temp in `periodic()`. Make it a local variable.
- `m_odometry` is package-private and not `final`.
- Lines 45–63: commented-out Spark modules (goes away with #9).
- `kGyroReversed` is applied to `getTurnRate()` but not to `getRotation2d()` / `getHeading()`. If it is ever set to `true`, the rate and the heading will disagree.

**`drive/DriveConstants.java`**: most fields are unused: `odometryFrequency` (only by the unused Pigeon class), `driveBaseRadius`, `moduleTranslations`, `*ZeroRotation`, `driveMotorCurrentLimit`, `driveEncoder*Factor`, `driveKp/Kd/Ks/Kv`, `driveSimKs/Kv` (needed once #4 is fixed), `turnInverted`, `turnEncoder*`, `turnKp/Kd`, `turnPIDMin/MaxInput`.

**`GyroIO` / `GyroIOPigeon2`**: not used anywhere. `GyroIOPigeon2` also has a commented-out odometry queue. Either wire up a `GyroIO` (see #3) or delete them.

**`ModuleIO.ModuleIOInputs`**: filled by `ModuleIOSim` but never read or logged.

---

## Low: smaller smells and risks

- **Update order in `Drive.periodic()`:** odometry → Field2d → module `periodic()`. Once #1 is fixed, step the modules first so odometry uses this loop's positions.
- **Moment of inertia:** `turnMomentOfInertia = 0.025 kg·m²` is high for a MAXSwerve azimuth. About 0.004 is typical, so the sim will turn more slowly than the real module. `driveMomentOfInertia = 0.025` is close to `(m/4)·r²` for a ~70 kg robot, which is reasonable. Both are marked TODO.
- **Motor mismatch, not sim-only but affects it:** the drive motor is a Vortex (`SparkFlex`, `getNeoVortex`), but `ModuleConstants.kDrivingMotorFreeSpeedRps` uses `NeoMotorConstants.kFreeSpeedRpm = 5676` (NEO). The Vortex free speed is about 6784 RPM, so the SPARK kV feedforward in `ModuleConfig.alpha()` is about 20% too high. `kDriveWheelFreeSpeedRps` is off for the same reason.
- **Magic numbers:** `ModuleConfig.alpha()` hard-codes current limits 50 / 20 while `DriveConstants` has `driveMotorCurrentLimit = 50` / `turnMotorCurrentLimit = 20`. Use one source.
- **Telemetry keys:** `ModuleIOSim` logs `Swerve/TurnVoltage/<id>` and `ModuleIOSpark` logs `Swerve/AppliedOutput/<id>`. They have different names and units (V vs duty cycle), so dashboards cannot compare sim and real. Prefer `FL/FR/RL/RR` names over CAN IDs, and log the same fields from `ModuleIOInputs` in both.
- **Allocation every loop:** `new SwerveModulePosition[] {...}` is built in `periodic()` and `resetOdometry()`. A `getModulePositions()` helper removes the three copies.
- **Header/attribution:** `Drive.java` has the WPILib header, `ModuleConfig.java` has none, and the IO files have the 6328 header. This is fine but worth making consistent (keep the 6328 BSD notice where 6328 code is used).
- **GradleRIO version:** `build.gradle` uses `2027.0.0-alpha-8`, while `.wpilib/wpilib_preferences.json` says `2027_alpha7`. This is minor, but the VS Code extension uses the prefs value.

**Crash risk:** I found no null, divide-by-zero, or index risks in the sim path. The module arrays are fixed at 4, and `desaturateWheelVelocities` handles a max of 0. The one behavior to watch: after #1/#2 are fixed and before #4 is fixed, the drive loop will saturate at ±12 V, and the sim robot will shoot away at full speed.

---

## Suggested fix order

1. Fix units in `ModuleIOSim` (#4–#7) so that it works in wheel rad, rad/s, and radians internally.
2. Set the closed-loop flags and feedforward in `setDesiredVelocity()` (#2).
3. Call `updateInputs()` from `Drive.periodic()` before odometry (#1, ordering).
4. Add the sim yaw integration (#3).
5. Then the refactor: `Drive` takes `ModuleIO[]` + `GyroIO` from `BuildSubsystem`, with one `Module` class for the shared math (#8–#10).
6. Delete dead code and unused constants.
