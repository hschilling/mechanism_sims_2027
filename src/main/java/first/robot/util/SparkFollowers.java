package first.robot.util;

import org.wpilib.hardware.bus.CANPort;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import first.robot.Constants.CanIDs;

/**
 * Helper for mechanisms driven by two motors: a LEADER that the code commands,
 * and a FOLLOWER that copies the leader's output.
 *
 * <p>
 * Only the leader is commanded and read by the code. The follower just mirrors
 * the leader's voltage, so the mechanism gets both motors' torque.
 */
public final class SparkFollowers {
    private SparkFollowers() {
        // static helper only
    }

    /**
     * Creates and configures a SPARK MAX that follows {@code leader}.
     *
     * @param canPort          CAN bus the follower is on
     * @param followerCanId    follower's CAN ID, or {@link CanIDs#NO_FOLLOWER} if
     *                         the mechanism has only one motor
     * @param leader           the leader SPARK MAX (already created)
     * @param leaderConfig     the leader's config. The follower copies its
     *                         settings (current limit, idle mode, ...)
     * @param followerInverted true if the follower must spin OPPOSITE the leader,
     *                         for example two motors facing each other on one
     *                         shaft
     * @return the follower, or null if {@code followerCanId} is
     *         {@link CanIDs#NO_FOLLOWER}
     */
    public static SparkMax createFollower(
            CANPort canPort,
            int followerCanId,
            SparkMax leader,
            SparkMaxConfig leaderConfig,
            boolean followerInverted) {
        if (followerCanId == CanIDs.NO_FOLLOWER) {
            return null;
        }

        SparkMax follower = new SparkMax(canPort, followerCanId, MotorType.kBrushless);

        SparkMaxConfig followerConfig = new SparkMaxConfig();
        // Copy the leader's settings so both motors get the same current limit
        // and idle mode.
        followerConfig.apply(leaderConfig);
        // Turn OFF the copied soft limits. Soft limits are checked against the
        // follower's OWN encoder. If the follower spins opposite the leader, its
        // encoder counts the other way, so the copied limits would be wrong and
        // could stop the follower. The leader's soft limits still protect the
        // mechanism, and the follower just copies the leader's output.
        followerConfig.softLimit
                .forwardSoftLimitEnabled(false)
                .reverseSoftLimitEnabled(false);
        // Mirror the leader's output. When a SPARK is a follower, its own
        // inverted() setting is ignored; this flag decides the direction.
        followerConfig.follow(leader, followerInverted);

        follower.configure(
                followerConfig,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
        return follower;
    }
}
