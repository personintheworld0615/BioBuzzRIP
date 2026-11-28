package org.firstinspires.ftc.teamcode.Opmodes.Prod.Auto.Blue;

import static com.pedropathing.ivy.commands.Commands.*;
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

@Autonomous(name = "Blue Good Auto")
@Config
public class BlueGoodAuto extends LinearOpMode {

    public static Follower follower;
    public static Robot robot;

    public static PoseFactory poseFactory = PoseFactory.degrees();

    // RedBottomAuto poses rotated 180 degrees about the field center: (144 - x, 144 - y, heading + 180)
    public static Pose start = poseFactory.of(141.5 - 52.8345, 141.5 - 6.7338, 0);
    public static Pose gardenPoint = poseFactory.of(141.5 - 6.8707, 141.5 - 6.4971, 0);
    public static Pose shootingPoint = poseFactory.of(141.5 - 54.99, 141.5 - 119.3, 180);
    public static Pose shootingPointCtrl1 = poseFactory.of(141.5 - 38.3716, 141.5 - 20.7982, 180);
    public static Pose shootingPointCtrl2 = poseFactory.of(141.5 - 15.4713, 141.5 - 98.2886, 180);
    public static Pose flowerIntakePoint = poseFactory.of(141.5 - 46.4569, 141.5 - 125.994, 270);
    public static Pose flowerIntakePointCtrl1 = poseFactory.of(141.5 - 48.1417, 141.5 - 115.3172, 180);

    // backed off from the flower so the flower intake can go up without hitting it
    public static Pose flowerBackupPoint = poseFactory.of(141.5 - 46.4569, 141.5 - 119.994, 270);
    public static Pose endPoint = poseFactory.of(141.5 - 10.4114, 141.5 - 107.508, 180);

    public static double gardenIntakeMs = 750;
    public static double flowerIntakeMs = 750;

    public static Path goToGarden() {
        return Paths.line(start, gardenPoint).linear(start, gardenPoint);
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
                .setExecute(() -> robot.intake.setPowers(1.0, 0.7))
                .setEnd(endCondition -> robot.intake.stop())
                .requiring(robot.intake);
    }

    public static Command shoot() {
        return robot.autonShootSequence(true);
    }

    public static Command autoRoutine() {
        return sequential(
                // robot commands commented out for now, paths only
                // drive to garden and intake
//                deadline(
                        sequential(
                                follow(follower, goToGarden()),
                                waitMs(gardenIntakeMs)
                        ),
//                        runIntake()//fix a bit
//                ),

                // garden -> shoot
                follow(follower, shootGarden()),
//                shoot(),

                // shoot -> flower, flower intake down and intaking
//                robot.intake.flowerIntakeDown(),
//                deadline(
                        sequential(
                                follow(follower, intakeFlower()),
                                waitMs(flowerIntakeMs)
                        ),
//                        runIntake()
//                ),

                // back off the flower, then raise the flower intake
                follow(follower, flowerBackup()),
//                robot.intake.flowerIntakeUp(),

                // flower -> shoot
                follow(follower, flowerToShoot()),
//                shoot(),

                // park
                follow(follower, shootToLeave())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap, follower, gamepad1, gamepad2, false);

        // Robot's constructor sets the pose to (72, 72, 0), so set the start pose after it
        follower.setPose(start);
        follower.update();

        waitForStart();

        if (isStopRequested()) return;

        Scheduler.schedule(autoRoutine());

        while (opModeIsActive() && !isStopRequested()) {
            follower.update();
            PoseStorage.mypose = follower.pose();
            Scheduler.execute();;

        }
    }
}
