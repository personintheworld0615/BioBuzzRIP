package org.firstinspires.ftc.teamcode.Opmodes.Prod.Auto.Red;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

public class NavaleAuto extends LinearOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56.0173, 5.9076, 180);
    private final Pose path1 = poseFactory.of(9.5749, 5.9061, 180);
    private final Pose point2Start = poseFactory.of(9.5749, 5.9061, 180);
    private final Pose point2 = poseFactory.of(25.9194, 12.5805, 120);
    private final Pose point3Start = poseFactory.of(25.9194, 12.5805, 90);
    private final Pose point3 = poseFactory.of(12.5074, 46.1334, 180);
    private final Pose point3Control1 = poseFactory.of(27.382, 47.6812, 0);
    private final Pose point4 = poseFactory.of(19.9996, 45.9686, 178.7398);
    private final Pose point5 = poseFactory.of(51.2007, 21.5124, 141.9099);
    private final Pose point6 = poseFactory.of(10.1053, 91.5027, 180);
    private final Pose point6Segment2Start = poseFactory.of(10.1053, 91.5027, 120);
    private final Pose point6Segment2End = poseFactory.of(10.1053, 91.5027, 180);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }

    public Path path5() {
        return Paths.line(point4, point5).reverseTangent();
    }

    public Path path6() {
        return Paths.line(point5, point6).heading(Interpolator.piecewise().until(0.9107, Interpolator.tangent).until(1, Interpolator.linear(point6Segment2Start, point6Segment2End)));
    }
    @Override
    public void runOpMode() throws InterruptedException {
            
    }
}
