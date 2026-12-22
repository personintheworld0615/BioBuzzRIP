package org.firstinspires.ftc.teamcode.Opmodes.Testers;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Util.MyTelem;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;

import java.util.List;

// Same as Main Tele, but lets you flip bulk caching mode live from Dashboard
// and compare loop times. Bulk caching mode resets to OFF every time a new
// OpMode starts, so nothing here leaks into other OpModes.
@Config
@TeleOp(name = "Bulk Cache Tester", group = "Testers")
public class BulkCacheTester extends LinearOpMode {

    // OFF = SDK default (one hub read per sensor call)
    // AUTO = SDK refreshes the cache when you read the same value twice
    // MANUAL = we clear the cache once at the top of every loop
    public static LynxModule.BulkCachingMode CACHE_MODE = LynxModule.BulkCachingMode.MANUAL;

    @Override
    public void runOpMode() throws InterruptedException {
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        LynxModule.BulkCachingMode appliedMode = CACHE_MODE;
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(appliedMode);
        }

        Follower follower = Constants.create(hardwareMap);

        Robot robot = new Robot(
                hardwareMap,
                follower,
                gamepad1,
                gamepad2,
                true
        );
        Scheduler.reset();

        MyTelem.init(telemetry);
        MyTelem.addData("Hubs found", allHubs.size());
        MyTelem.addLine("Ready");
        MyTelem.update();

        waitForStart();

        ElapsedTime loopTimer = new ElapsedTime();
        double avgLoopMs = 0;

        while (opModeIsActive()) {
            // Apply mode changes from Dashboard
            if (CACHE_MODE != appliedMode) {
                appliedMode = CACHE_MODE;
                for (LynxModule hub : allHubs) {
                    hub.setBulkCachingMode(appliedMode);
                }
                avgLoopMs = 0;
            }

            if (appliedMode == LynxModule.BulkCachingMode.MANUAL) {
                for (LynxModule hub : allHubs) {
                    hub.clearBulkCache();
                }
            }

            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            avgLoopMs = avgLoopMs == 0 ? loopMs : avgLoopMs * 0.95 + loopMs * 0.05;

            MyTelem.addData("Cache Mode", appliedMode);
            MyTelem.addData("Loop ms", loopMs);
            MyTelem.addData("Avg Loop ms", avgLoopMs);
            MyTelem.addData("Avg Loop Hz", avgLoopMs > 0 ? 1000.0 / avgLoopMs : 0);

            MyTelem.addData("X", robot.follower.pose().x());
            MyTelem.addData("Y", robot.follower.pose().y());
            MyTelem.addData("Heading", Math.toDegrees(robot.follower.pose().heading()));

            MyTelem.addData("Target RPM", robot.shooter.getTargetRpm());
            MyTelem.addData("RPM 1", robot.shooter.getRPM());
            MyTelem.addData("RPM 2", robot.shooter.getRPM2());
            MyTelem.addData("RPM Good", robot.shooter.isRPMGood());

            MyTelem.addLine(robot.turret.getTelemetry());
            MyTelem.addLine(robot.intake.getTelemetry());

            robot.update();
        }
    }
}
