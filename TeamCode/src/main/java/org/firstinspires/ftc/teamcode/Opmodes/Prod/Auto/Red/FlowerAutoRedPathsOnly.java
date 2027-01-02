package org.firstinspires.ftc.teamcode.Opmodes.Prod.Auto.Red;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.Opmodes.Prod.Auto.Red.FlowerAutoRedGood.*;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Util.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;

// Same paths as FlowerAutoRedGood, drivetrain only.
// Mechanisms are set to their init position and held there.
@Autonomous(name = "Flower Auto Red Paths Only")
@Config
public class FlowerAutoRedPathsOnly extends LinearOpMode {

    public static Command pathsOnlyRoutine() {
        return sequential(
                followWithTimeout(path1()),
                followWithTimeout(path2()),
                followWithTimeout(path3()),
                followWithTimeout(path4()),
                followWithTimeout(path5())
        );
    }

    @Override
    public void runOpMode() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap, follower, gamepad1, gamepad2, true);

        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setPosition(BLOCKER_CLOSED);

        // Init position: flower up, turret centered.
        Scheduler.schedule(robot.flower.up());
        Scheduler.schedule(robot.turret.defaultCommand());
        Scheduler.execute();

        follower.setPose(start);
        follower.update();

        waitForStart();

        if (isStopRequested()) return;

        Scheduler.schedule(pathsOnlyRoutine());

        while (opModeIsActive() && !isStopRequested()) {

            PoseStorage.mypose = follower.pose();

            follower.update();
            // robot.pinpointGuard.update();
            Scheduler.execute();
        }
    }
}
