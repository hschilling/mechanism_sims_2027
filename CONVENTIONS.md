# Conventions

How to write a subsystem in this repo. Copy the arm, elevator, or flywheel. Background and history are in [CONSISTENCY_REVIEW.md](CONSISTENCY_REVIEW.md).

## 1. Layers

`Subsystem` → `XxxIO` interface → `XxxIOSpark` (real hardware) and `XxxIOSim`.

- `XxxIOSim extends XxxIOSpark`. The real SPARK configuration runs in sim, wrapped in REV's `SparkMaxSim`, so sim and robot share one set of gains and limits.
- Drive is the exception: `SwerveModuleIOSparkSim` follows the same pattern, and `SwerveModuleIOWpilibSim` is the WPILib-only alternative. `SwerveSimConstants.USE_REV_SPARK_SIM` picks one.

## 2. IO interface

- `updateStates(XxxIOStates states)` plus setters. No getters.
- All methods are abstract (no `default` no-ops), so a forgotten method is a compile error. "No hardware" is a named class, such as `GyroIONone`.
- The subsystem reads sensor values only from `states`.
- State fields are named `XxxIOStates`, never "Inputs".

## 3. Units

- SI in the IO layer and in state fields: meters, m/s, radians, rad/s, volts, amps.
- Every field, method, and telemetry key ends with its unit: `Meters`, `MetersPerSec`, `Radians`, `RadPerSec`, `Volts`, `Amps`.
- Method names: `set<Thing><Position|Velocity><Unit>` and `reset<Thing>Position`.
- The one exception is the flywheel, which uses RPM. It is written down in the `FlywheelIO` Javadoc.

## 4. Per-robot values

- Everything that differs between robots is in a `XxxConfig` record with `alpha()` / `beta()` (and `comp()` when it exists): motor, gearing, geometry, CAN IDs, SPARK settings, profile limits.
- `BuildSubsystem` picks the config by robot type.
- `Constants.java` holds only values shared across subsystems (loop period, controller ports, CAN ID list).
- Constants are `public static final`, UPPER_SNAKE, with a unit suffix when they have a unit.

## 5. Telemetry

- Key format: `<Subsystem>/<Name><Unit>`, PascalCase. Example: `Arm/PositionDegrees`.
- Use one unit per quantity type within a subsystem (degrees for position and velocity, or radians for both).
- Closed-loop mechanisms log the same set: position, velocity, goal, setpoint, setpoint velocity, `ClosedLoopActive`, `AppliedVolts`, `CurrentAmps`.

## 6. Sim

- Loop time comes from `Constants.LOOP_PERIOD_SECONDS`.
- Each IO sim reports its battery current to `SimBattery` in `updateStates()`. `Robot.simulationPeriodic()` applies the total once per loop. Never call `RoboRioSim.setVInVoltage` from an IO class.
- Disable behavior comes from REV's SPARK sim. Don't add a manual disable check.
- If you override `resetPosition()` in a sim, also set the `SparkSim` position (with a null check, because the parent constructor calls it first).

## 7. Commands

- Every closed-loop subsystem exposes `atGoal()` (or `atSpeed()` for velocity).
- `goTo...Command` ends immediately and the mechanism keeps holding. `goTo...AndWaitCommand` ends when `atGoal()` is true, and the mechanism keeps holding.
- `runVelocityCommand` (flywheel) stops the mechanism when the command ends.
- A disabled robot clears `closedLoopActive` and sends 0 V, which replaces the SPARK's stored position setpoint so it can't drive back to the old goal on re-enable. The next "go to" command resyncs from the measured position. Schedule it again after re-enable.

## 8. Style

- No ternary operators. Use `if` / `else`.
- No field prefix (`m_`).
- Spotless (google-java-format AOSP) runs before every compile. Don't fight it.
- Every class opens with a short Javadoc: what it is, which layer, which units.
- No leftover `println`, and no tutorial comments like "Step 7".
