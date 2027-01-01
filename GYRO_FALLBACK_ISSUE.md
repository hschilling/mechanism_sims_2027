# Drive: keep estimating robot heading if the gyro disconnects

## Why

Right now everything that needs the robot's heading reads it straight from the Pigeon 2:
- the pose estimator,
- field-relative driving,
- heading correction,
- the logged gyro angle.

If the Pigeon drops off the CAN bus during a match (loose wire, brownout, damaged connector), the heading freezes. Field-relative driving then goes wrong and the pose estimate drifts off.

Swerve modules already tell us enough to estimate rotation. If we know how far each wheel moved and which way it was pointing, kinematics can tell us how much the robot turned. That estimate is not as good as a gyro (wheels slip), but it is far better than a frozen heading. It keeps the robot drivable until the end of the match.

This is the same approach 6328 (Mechanical Advantage) uses in their drive code:

```java
// Update gyro angle
if (gyroInputs.connected) {
  // Use the real gyro angle
  rawGyroRotation = gyroInputs.odometryYawPositions[i];
} else {
  // Use the angle delta from the kinematics and module deltas
  Twist2d twist = kinematics.toTwist2d(moduleDeltas);
  rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
}
```

A working example for our MAXSwerve setup is in the `mechanism_sims_2027` repo: `Drive.periodic()` in `src/main/java/first/robot/subsystems/drive/Drive.java`. Their code and ours are built differently, so don't copy it line for line. Use it to see the idea working.

## What to do

All of this is in `src/main/java/frc/robot/subsystems/drive/`.

### 1. Let the gyro say whether it is connected

- Add `boolean isConnected()` to `gyro/GyroIO.java` and a matching pass-through in `gyro/Gyro.java`.
- `gyro/GyroHardware.java`: Phoenix 6 has `pigeon.isConnected()`. It returns false if the Pigeon has not been heard from for 0.5 s. **Check this on the real robot.** We call `optimizeBusUtilization()`, so make sure `isConnected()` still returns `true` while the Pigeon is plugged in. If it doesn't, use the yaw signal's status instead: `pigeon.getYaw(false).getStatus().isOK()`.
- `gyro/GyroSim.java`: return a field that defaults to `true`, and add `setConnected(boolean)` so we can fake a failure in sim (see Testing).

### 2. Keep our own heading in `DriveSubsystem`

Add two fields:
- `Rotation2d rawGyroRotation`: the heading we trust.
- `SwerveModulePosition[] lastModulePositions`: the module positions from the last loop.

Initialize them in the constructor.

Then, at the top of `periodic()`, before `poseEstimator.updateWithTime(...)`:
1. Get the current module positions. A small `getModulePositions()` helper is a good idea, because the same 4-element array is built in several places already.
2. If the gyro is connected, set `rawGyroRotation` from `gyro.getYaw(true)`.
3. If it is not, use `DRIVE_KINEMATICS.toTwist2d(lastModulePositions, currentPositions)` and add `twist.dtheta` to `rawGyroRotation`.
4. Save the current positions into `lastModulePositions`.
5. Pass `rawGyroRotation` to `poseEstimator.updateWithTime(...)` instead of reading the gyro again.

**Watch out:** `toTwist2d(start, end)` throws an exception if the two arrays are different lengths. Make sure `lastModulePositions` is never `null` or empty.

### 3. Use `rawGyroRotation` everywhere the heading is read

Search `DriveSubsystem.java` for `gyro.getYaw(`. Every place that means "which way is the robot facing" should use `rawGyroRotation` instead:
- The `poseEstimator` constructor
- `resetOdometry()`
- `resetOdometryAfterGyro()`
- `currentAngle` in the drive command (field-relative and heading correction)
- `getYaw()`
- `logAndUpdateDriveSubsystemStates()`

Calls to `gyro.setYaw(...)` stay as they are. When we reset the gyro, also set `rawGyroRotation` to the same value. If you don't, the fallback keeps counting from the old heading.

`getYawPerSecond()` uses the Pigeon's angular velocity, so it is also wrong when the gyro is out. When disconnected, use `twist.dtheta / dt` instead. Calculate `dt` from `Timer.getTimestamp()`, and check that `dt > 0` before dividing.

### 4. Handle the gyro coming back

If the Pigeon reconnects mid-match, its yaw will not match our estimate. It may have reset to 0 after a brownout. If we switch straight back to it, the heading jumps and field-relative driving jumps with it.

On the first loop where the gyro is connected again after being disconnected, call `gyro.setYaw(rawGyroRotation)` so the gyro picks up from our estimate. This needs a `boolean wasConnected` field to spot the change.

### 5. Tell the drive team

- Log `drive/GyroConnected` with `Telemetry.log(...)`.
- There is already an `alert` for `gyro.hasFault()`. Add a second alert (or extend that one) that says something like *"Gyro disconnected: heading estimated from wheels"* when `isConnected()` is false. The drive coach should know that field-relative driving may slowly drift.

### 6. Simulation

The `if (Robot.isSimulation())` block in `periodic()` already integrates rotation from the module velocities to fake a gyro. Leave it in place. It is how the simulated gyro gets a heading while it is "connected". Just make sure the fallback works when `GyroSim.setConnected(false)` is set.

## Testing

**In simulation**
1. Drive and rotate. The Field2d robot should rotate the same as before your change.
2. Set the simulated gyro to disconnected. You can add a temporary button binding, or use a Tunable that calls `GyroSim.setConnected(false)`.
3. Keep driving and rotating. The robot on Field2d should keep rotating correctly, and field-relative driving should still work.
4. Reconnect the gyro. The heading should **not** jump.

**On the robot (robot on blocks or on the cart first, with a mentor present)**
1. Check that `drive/GyroConnected` is `true` with everything plugged in (see the note in step 1 about `optimizeBusUtilization`).
2. Unplug the Pigeon's CAN connection. `drive/GyroConnected` should turn false within about half a second, and the alert should appear.
3. Plug it back in and check that the heading does not jump.
4. Then on the floor: drive a few laps with the Pigeon unplugged to see how fast the wheel-based heading drifts. Write the result in this issue.

## Done when

- [ ] `GyroIO` / `Gyro` / `GyroHardware` / `GyroSim` have `isConnected()`
- [ ] `DriveSubsystem` keeps `rawGyroRotation` and uses it for the pose estimator, field-relative driving, heading correction, and logging
- [ ] The heading keeps updating in sim with the gyro disconnected
- [ ] No heading jump when the gyro reconnects
- [ ] `drive/GyroConnected` is logged and an alert shows when the gyro is out
- [ ] Tested on the real robot with the Pigeon unplugged, with drift results noted here
- [ ] No new exceptions: guard against `null`/empty arrays and divide-by-zero

## Hints

- `Twist2d.dtheta` is in **radians**.
- `SwerveModulePosition.distance` must be in **meters** for the twist to be right. Our `SwerveModule.getPosition()` already returns meters.
- The pose estimator also adds vision measurements. Those can correct the *position* while the gyro is out, but the heading we feed it each loop still has to come from `rawGyroRotation`.
