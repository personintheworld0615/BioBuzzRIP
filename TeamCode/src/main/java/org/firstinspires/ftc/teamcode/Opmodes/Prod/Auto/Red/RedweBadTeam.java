package org.firstinspires.ftc.teamcode.Opmodes.Prod.Auto.Red;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;

@Autonomous(name = "Red When We bad real")
@Config
public class RedweBadTeam extends LinearOpMode {

    public static Follower follower;
    public static final PoseFactory poseFactory = PoseFactory.degrees();

    public static final Pose start = poseFactory.of(64.66022508259913, 135.57197595447872, 270);
    public static final Pose end = poseFactory.of(8.78, 116.89, 270);
    public static final Pose control = poseFactory.of(69.52, 103.81, 270);


    public static Robot robot;

    public static Path path1() {
        return Paths.curve(start, control, end)
                .linear(start,end );
    }


    public static Command autoRoutine() {
        return sequential(
                //shoot
//                parallel(
//                        follow(follower, path1()),
//                        sequential(
//                                waitUntil(() -> follower.completion() > 0.6),
//                                robot.autoIntakeCommand(500)
//                        )
//                ),
                follow(follower, path1())

        );
    }

    public static Command shoot() {
        return robot.autonShootSequence(true);
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();

        if (isStopRequested()) return;

        Scheduler.schedule(autoRoutine());

        while (opModeIsActive() && !isStopRequested()) {
            Scheduler.execute();
            follower.update();
        }
    }
}