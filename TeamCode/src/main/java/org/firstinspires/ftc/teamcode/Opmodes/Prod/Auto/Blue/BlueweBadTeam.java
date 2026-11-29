package org.firstinspires.ftc.teamcode.Opmodes.Prod.Auto.Blue;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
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

import org.firstinspires.ftc.teamcode.Util.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;

@Autonomous(name = "Blue When We Bad renamed")
@Config
public class BlueweBadTeam extends LinearOpMode {

    public static Follower follower;
    public static final PoseFactory poseFactory = PoseFactory.degrees();

    public static final Pose start = poseFactory.of(77.21493552679883, 5.262300959067547, 90);
    public static final Pose end = poseFactory.of(132, 26.04, 90);
    public static final Pose control = poseFactory.of(87.2, 27.72, 90);


    public static Robot robot;

    public static Path path1() {
        return Paths.curve(start, control, end)
                .linear(start,end );
    }


    public static Command autoRoutine() {
        return sequential(

                waitMs(15000),
shoot(),                   waitMs(5000),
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
        robot = new Robot(hardwareMap,follower,gamepad1,gamepad2,false);
        waitForStart();

        if (isStopRequested()) return;

        Scheduler.schedule(autoRoutine());
        Scheduler.schedule(robot.turret.aimCommand());

        while (opModeIsActive() && !isStopRequested()) {
            Scheduler.execute();
            follower.update();
            PoseStorage.mypose = follower.pose();

        }
    }
}