package org.firstinspires.ftc.teamcode.Opmodes.Prod.Auto.Red;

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

@Autonomous(name = "Main Tip down auto")
@Config
public class MainBadAuto extends LinearOpMode {

    public static Follower follower;
    public static final PoseFactory poseFactory = PoseFactory.degrees();

//    public static final Pose start = poseFactory.of(57.92517547723936, 135.09235761288545, 270);
//    public static final Pose end = poseFactory.of(14.48, 111.87, 270);
//    public static final Pose control = poseFactory.of(69.52, 101.12, 270);

    public static final Pose start = poseFactory.of(57.5, 135.57197595447872, 270);
    public static final Pose end = poseFactory.of(8.78, 116.89, 270);
    public static final Pose control = poseFactory.of(69.52, 103.81, 270);
    public static Robot robot;

    public static Path path1() {
        return Paths.curve(start, control, end)
                .linear(start,end );
    }

    public static Command autoRoutine() {
        return sequential(
                waitMs(10000),
                shoot(),
                waitMs(8000),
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
        robot = new Robot(hardwareMap,follower,gamepad1,gamepad2,true);
        follower.setPose(start);
        follower.update();
        waitForStart();

        if (isStopRequested()) return;

        Scheduler.schedule(robot.turret.defaultCommand());
        Scheduler.schedule(autoRoutine());

        while (opModeIsActive() && !isStopRequested()) {
            Scheduler.execute();
            follower.update();
            // robot.pinpointGuard.update();
            PoseStorage.mypose = follower.pose();
        }
    }
}