package org.firstinspires.ftc.teamcode.Opmodes.Prod.Teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Util.MyTelem;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;

@TeleOp(name = "Main Tele", group = "Competition")
public class MainTele extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.create(hardwareMap);

        Robot robot = new Robot(
                hardwareMap,
                follower,
                gamepad1,
                gamepad2,
                true
        );
        Scheduler.reset();

        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        MyTelem.init(telemetry);
        MyTelem.addLine("Ready");
        MyTelem.update();

        waitForStart();

        while (opModeIsActive()) {
            // add lines before robot.update(), it sends them
            MyTelem.addData("X", robot.follower.pose().x());
            MyTelem.addData("Y", robot.follower.pose().y());
            MyTelem.addData("Heading", Math.toDegrees(robot.follower.pose().heading()));
            MyTelem.addData("Pinpoint status", pinpoint.getDeviceStatus());
            MyTelem.addData("Pinpoint firmware", pinpoint.getDeviceVersion());
            MyTelem.addData("Pinpoint Y encoder", pinpoint.getEncoderY());
            // MyTelem.addData("Pinpoint recoveries", robot.pinpointGuard.getRecoveries());

            MyTelem.addData("Target RPM", robot.shooter.getTargetRpm());
            MyTelem.addData("RPM 1", robot.shooter.getRPM());
            MyTelem.addData("RPM 2", robot.shooter.getRPM2());
            MyTelem.addData("RPM Good", robot.shooter.isRPMGood());
            MyTelem.addData("Distance", robot.shooter.getDitance());

            MyTelem.addLine(robot.turret.getTelemetry());
            MyTelem.addLine(robot.intake.getTelemetry());

            robot.update();
        }
    }
}