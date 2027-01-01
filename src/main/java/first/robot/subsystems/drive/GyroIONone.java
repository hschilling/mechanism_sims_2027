package first.robot.subsystems.drive;

/** Placeholder gyro for when there is none (sim). It reports connected = false. */
public class GyroIONone implements GyroIO {
    @Override
    public void updateStates(GyroIOStates states) {
        states.connected = false;
    }

    @Override
    public void resetYaw() {}
}
