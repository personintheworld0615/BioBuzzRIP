package org.firstinspires.ftc.teamcode.Opmodes.Prod.Teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Util.MyTelem;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;

@TeleOp(name = "Teleop REAL BLUE", group = "Competition")
public class TeleopBlue extends LinearOpMode {

        @Override
        public void runOpMode() throws InterruptedException {
            Follower follower = Constants.create(hardwareMap);

        Robot robot = new Robot(
                hardwareMap,
                follower,
                gamepad1,
                gamepad2,
                false
        );
            Scheduler.reset();
        waitForStart();

        while (opModeIsActive()) {
            robot.update();
        }
    }
}