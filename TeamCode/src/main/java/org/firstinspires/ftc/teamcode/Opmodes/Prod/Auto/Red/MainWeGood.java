
package org.firstinspires.ftc.teamcode.Opmodes.Prod.Auto.Red;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.race;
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

@Autonomous(name = "Main Tip Up auto")
@Config
public class MainWeGood extends LinearOpMode {

    public static Follower follower;
    public static Robot robot;
    public static Servo blocker;

    public static PoseFactory poseFactory = PoseFactory.degrees();

    public static Pose start = poseFactory.of(52.8345, 6.7338, 180);
    public static Pose gardenPoint = poseFactory.of(7, 6.4971, 180);
    public static Pose shootingPoint = poseFactory.of(55, 130, 0);
    public static Pose shootingPointCtrl1 = poseFactory.of(38.3716, 20.7982, 0);
    public static Pose shootingPointCtrl2 = poseFactory.of(15.4713, 98.2886, 0);
    public static Pose flowerIntakePoint = poseFactory.of(46.4569, 125.994, 90);
    public static Pose flowerIntakePointCtrl1 = poseFactory.of(48.1417, 115.3172, 0);
    public static Pose flowerBackupPoint = poseFactory.of(46.4569, 119.994, 90);
    public static Pose endPoint = poseFactory.of(13, 95.00, 180);

    public static double gardenIntakeMs = 2000;
    public static double maxspeed = 0.35;

    public static boolean gardenReached95 = false;

    public static Path goToGarden() {
        return Paths.line(start, gardenPoint)
                .linear(start, gardenPoint)
                .with(Constants.foresightConfig.maxPathSpeed.at(maxspeed));
    }

    public static Path shootGarden() {
        return Paths.curve(
                gardenPoint,
                shootingPoint,
                shootingPointCtrl1,
                shootingPointCtrl2
        ).linear(gardenPoint, shootingPoint);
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

    public static Command runIntake() {
        return Command.build()
                .setExecute(() -> {
                    blocker.setPosition(0.6);
                    robot.intake.setPowers(1.0, 1.0);
                })
                .setEnd(endCondition -> robot.intake.stop())
                .requiring(robot.intake);
    }

    // Aim for 500ms before shooting.
    // Continue aiming throughout the shooting sequence.
    public static Command shoot() {
        return sequential(

                deadline(
                        waitMs(500),
                        robot.turret.aimCommand()
                ),

                deadline(
                        robot.autonShootSequence(true),
                        robot.turret.aimCommand()
                )
        );
    }

    // Path automatically ends when:
    // 1. The path finishes normally.
    // 2. 10 seconds pass.
    public static Command followWithTimeout(Path path) {
        return race(
                waitMs(10000),
                follow(follower, path)
        );
    }

    public static Command autoRoutine() {

        gardenReached95 = false;

        return sequential(

                // Initial shooting
                shoot(),

                // Garden intake
                deadline(
                        sequential(

                                // Follow garden path until 95% or 10 seconds.
                                race(
                                        waitMs(10000),

                                        follow(follower, goToGarden())
                                                .until(() -> {
                                                    if (follower.completion() >= 0.95) {
                                                        gardenReached95 = true;
                                                        return true;
                                                    }
                                                    return false;
                                                })
                                ),

                                // Only wait 3 seconds if 95% was reached.
                                conditional(
                                        () -> gardenReached95,
                                        waitMs(gardenIntakeMs),
                                        instant(() -> {})
                                )
                        ),

                        runIntake()
                ),

                // Return to shooting position (10s failsafe)
                followWithTimeout(shootGarden()),

                // Shoot again
                shoot(),

                // Leave (10s failsafe)
                followWithTimeout(shootToLeave())
        );
    }

    @Override
    public void runOpMode() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap, follower, gamepad1, gamepad2, true);

        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setPosition(0.15);

        follower.setPose(start);
        follower.update();

        waitForStart();

        if (isStopRequested()) return;

        // Turret stays centered whenever it isn't aiming.
        Scheduler.schedule(robot.turret.defaultCommand());

        Scheduler.schedule(autoRoutine());

        while (opModeIsActive() && !isStopRequested()) {

            PoseStorage.mypose = follower.pose();

            follower.update();
            // robot.pinpointGuard.update();
            Scheduler.execute();
        }
    }
}
