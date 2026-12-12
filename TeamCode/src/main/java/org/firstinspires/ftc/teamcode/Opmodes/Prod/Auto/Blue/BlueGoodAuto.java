
package org.firstinspires.ftc.teamcode.Opmodes.Prod.Auto.Blue;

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

@Autonomous(name = "Blue Good Auto RUN")
@Config
public class BlueGoodAuto extends LinearOpMode {

    public static Follower follower;
    public static Robot robot;
    public static Servo blocker;

    public static PoseFactory poseFactory = PoseFactory.degrees();

    // 180-degree rotational mirror of RedWeGood
    // xBlue = 141.5 - xRed
    // yBlue = 141.5 - yRed
    // headingBlue = headingRed + 180

    public static Pose start =
            poseFactory.of(141.5 - 52.8345, 141.5 - 6.7338, 0);

    public static Pose gardenPoint =
            poseFactory.of(141.5 - 9, 141.5 - 6.4971, 0);

    public static Pose shootingPoint =
            poseFactory.of(141.5 - 52.84, 141.5 - 6.7330, 0);

    public static Pose flowerIntakePoint =
            poseFactory.of(141.5 - 46.4569, 141.5 - 125.994, 270);

    public static Pose flowerIntakePointCtrl1 =
            poseFactory.of(141.5 - 48.1417, 141.5 - 115.3172, 180);

    // Backed off from the flower so the flower intake can go up
    // without hitting it
    public static Pose flowerBackupPoint =
            poseFactory.of(141.5 - 46.4569, 141.5 - 119.994, 270);

    public static Pose endPoint =
            poseFactory.of(141.5 - 10.4114, 141.5 - 95.00, 180);

    // Same settings as red
    public static double gardenIntakeMs = 2000;
    public static double maxspeed = 0.25;

    public static Path goToGarden() {
        return Paths.line(start, gardenPoint)
                .linear(start, gardenPoint)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(maxspeed)
                );
    }

    public static Path shootGarden() {
        return Paths.line(gardenPoint, shootingPoint)
                .linear(gardenPoint, shootingPoint);
    }

    public static Path intakeFlower() {
        return Paths.curve(
                shootingPoint,
                flowerIntakePointCtrl1,
                flowerIntakePoint
        ).linear(shootingPoint, flowerIntakePoint);
    }

    public static Path flowerBackup() {
        return Paths.line(flowerIntakePoint, flowerBackupPoint)
                .linear(flowerIntakePoint, flowerBackupPoint);
    }

    public static Path flowerToShoot() {
        return Paths.line(flowerBackupPoint, shootingPoint)
                .linear(flowerBackupPoint, shootingPoint);
    }

    public static Path shootToLeave() {
        return Paths.line(shootingPoint, endPoint)
                .linear(shootingPoint, endPoint);
    }

    // Runs until its command group ends
    public static Command runIntake() {
        return Command.build()
                .setExecute(() -> {
                    blocker.setPosition(0.6);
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

        robot = new Robot(
                hardwareMap,
                follower,
                gamepad1,
                gamepad2,
                false
        );

        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setPosition(0.15);

        // Set starting pose after Robot constructor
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
