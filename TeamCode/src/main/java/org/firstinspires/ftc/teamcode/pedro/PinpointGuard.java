package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * A Pinpoint power cycle (battery dip, ESD, loose cable) wipes its config, so the X pod
 * goes back to FORWARD and reads backwards. This re-sends the config and restores the pose.
 */
public class PinpointGuard {
    // Offsets are in localizerConfig.offsetUnits
    private static final double OFFSET_TOLERANCE = 0.05;

    private final GoBildaPinpointDriver pinpoint;
    private final Follower follower;
    private final PinpointConfig config = Constants.localizerConfig;

    private Pose lastGoodPose;
    private int recoveries = 0;

    public PinpointGuard(HardwareMap hardwareMap, Follower follower) {
        this.follower = follower;
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
        lastGoodPose = follower.pose();
    }

    // Call right after follower.update()
    public void update() {
        double xOffset = pinpoint.getXOffset(config.offsetUnits.get());

        if (Math.abs(xOffset - config.xPodOffset.get()) > OFFSET_TOLERANCE) {
            configure();
            follower.setPose(lastGoodPose);
            recoveries++;
            return;
        }

        lastGoodPose = follower.pose();
    }

    public int getRecoveries() {
        return recoveries;
    }

    // Same setup PinpointLocalizer does in its constructor
    private void configure() {
        pinpoint.setOffsets(config.xPodOffset.get(), config.yPodOffset.get(), config.offsetUnits.get());
        pinpoint.setEncoderResolution(config.podType.get());
        pinpoint.setEncoderDirections(config.xPodDirection.get(), config.yPodDirection.get());
    }
}
