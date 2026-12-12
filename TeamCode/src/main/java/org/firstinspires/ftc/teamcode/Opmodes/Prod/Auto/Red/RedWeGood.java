package org.firstinspires.ftc.teamcode.Opmodes.Prod.Auto.Red;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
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
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Util.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;

import java.util.function.ObjLongConsumer;

@Autonomous(name = "Red We Good Auto RUN")
@Config
public class RedWeGood extends LinearOpMode {

    public static Follower follower;
    public static Robot robot;
    public static Servo blocker;

    public static PoseFactory poseFactory = PoseFactory.degrees();

    public static Pose start = poseFactory.of(52.8345, 6.7338, 180);
    public static Pose gardenPoint = poseFactory.of(9, 6.4971, 180);
    public static Pose shootingPoint = poseFactory.of(54.99, 130, 0);
    public static Pose shootingPointCtrl1 = poseFactory.of(38.3716, 20.7982, 0);
    public static Pose shootingPointCtrl2 = poseFactory.of(15.4713, 98.2886, 0);
    public static Pose flowerIntakePoint = poseFactory.of(46.4569, 125.994, 90);
    public static Pose flowerIntakePointCtrl1 = poseFactory.of(48.1417, 115.3172, 0);
    // backed off from the flower so the flower intake can go up without hitting it
    public static Pose flowerBackupPoint = poseFactory.of(46.4569, 119.994, 90);
    public static Pose endPoint = poseFactory.of(10.4114, 95.00, 0);

    // time spent sitting at each intake spot before driving off
    public static double gardenIntakeMs = 1000;
    public static double maxspeed = 0.4;


    public static Path goToGarden() {
        return Paths.line(start, gardenPoint)
                .linear(start, gardenPoint)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(maxspeed)
                );
    }

    public static Path shootGarden() {
        return Paths.curve(gardenPoint, shootingPointCtrl1, shootingPointCtrl2, shootingPoint).linear(gardenPoint, shootingPoint);
    }

    public static Path intakeFlower() {
        return Paths.curve(shootingPoint, flowerIntakePointCtrl1, flowerIntakePoint).linear(shootingPoint, flowerIntakePoint);
    }

    public static Path flowerBackup() {
        return Paths.line(flowerIntakePoint, flowerBackupPoint).linear(flowerIntakePoint, flowerBackupPoint);
    }

    public static Path flowerToShoot() {
        return Paths.line(flowerBackupPoint, shootingPoint).linear(flowerBackupPoint, shootingPoint);
    }

    public static Path shootToLeave() {
        return Paths.line(shootingPoint, endPoint).linear(shootingPoint, endPoint);
    }

    // intake.intake() ends as soon as the operator trigger is released, so in auto
    // it would stop instantly. This one runs until whatever group it's in ends it.
    public static Command runIntake() {
        return Command.build()
                .setExecute(() -> {
                    instant(()-> blocker.setPosition(0.6));
                    robot.intake.setPowers(1.0, 1.0);
                })
                .setEnd(endCondition -> robot.intake.stop())
                .requiring(robot.intake);
    }

    public static Command shoot() {
        return robot.autonShootSequence(true);
    }

    public static Command autoRoutine() {
        return sequential(
                shoot(),
                deadline(
                        sequential(
                                follow(follower, goToGarden()),
                                waitMs(gardenIntakeMs)
                        ),
                        runIntake()
                ),

                follow(follower, shootGarden()),

                shoot(),

                follow(follower, shootToLeave())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap, follower, gamepad1, gamepad2, true);
        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setPosition(0.15);
        // Robot's constructor sets the pose to (72, 72, 0), so set the start pose after it
        follower.setPose(start);
        follower.update();
        Scheduler.schedule(robot.turret.aimCommand());
        Scheduler.execute();
        waitForStart();

        if (isStopRequested()) return;

        Scheduler.schedule(autoRoutine());

        while (opModeIsActive() && !isStopRequested()) {
            PoseStorage.mypose = follower.pose();
            follower.update();
            Scheduler.execute();

        }
    }
}
