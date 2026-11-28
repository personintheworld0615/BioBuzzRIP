package org.firstinspires.ftc.teamcode.Opmodes.Testers;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.subsystem.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.subsystem.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystem.Turret;

/*
 * Shooting while moving tester.
 *
 * Instead of aiming the turret at the goal, it aims at a "virtual goal":
 *   virtualGoal = goal - robotVelocity * TIME_OF_FLIGHT
 * so the ball's sideways speed from the robot moving gets cancelled out.
 *
 * gamepad1:
 *   sticks        - drive
 *   B             - flywheel on/off
 *   right trigger - feed (only feeds once RPM is good unless REQUIRE_RPM is false)
 *   left bumper   - intake only
 *   A             - compensation on/off (compare shots with and without it)
 *   X             - reset pose to START
 */
@Config
@TeleOp(name = "Shoot On Move Tester", group = "Testers")
public class ShootOnMoveTester extends LinearOpMode {

    public static boolean red = true;

    public static double START_X = 72;
    public static double START_Y = 72;
    public static double START_HEADING_DEG = 0;

    // same goals as Turret/Shooter
    public static double RED_GOAL_X = 58;
    public static double BLUE_GOAL_X = 82;
    public static double TOP_GOAL_Y = 86;
    public static double BOTTOM_GOAL_Y = 55;
    public static double MIDLINE_Y = 70;

    public static double TARGET_RPM = 3200;
    public static double RPM_TOLERANCE = 100;
    public static boolean REQUIRE_RPM = true;

    // seconds the ball is in the air, tune this until moving shots go in
    public static double TIME_OF_FLIGHT = 0.4;
    public static boolean COMPENSATE = true;
    // flip this if the follower's velocity turns out to be robot-relative instead of field-relative
    public static boolean VELOCITY_ROBOT_FRAME = false;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Follower follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));

        Drivetrain drivetrain = new Drivetrain(hardwareMap, follower);
        Shooter shooter = new Shooter(hardwareMap, follower, red);
        Intake intake = new Intake(hardwareMap, gamepad1, gamepad2);
        // Turret's servo is private, so grab it directly and do the aiming here
        Servo turretServo = hardwareMap.get(Servo.class, "turret1");

        boolean flywheelOn = false;

        telemetry.addLine("Shoot On Move Tester ready");
        telemetry.addLine("B flywheel, RT feed, LB intake, A compensation, X reset pose");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            follower.update();
            drivetrain.combinedDrive(gamepad1);

            if (gamepad1.bWasPressed()) flywheelOn = !flywheelOn;
            if (gamepad1.aWasPressed()) COMPENSATE = !COMPENSATE;
            if (gamepad1.xWasPressed()) {
                follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
            }

            Pose pose = follower.pose();
            Velocity vel = follower.velocity();

            double vx = vel.vx;
            double vy = vel.vy;
            if (VELOCITY_ROBOT_FRAME) {
                double cos = Math.cos(pose.heading());
                double sin = Math.sin(pose.heading());
                double fieldVx = vx * cos - vy * sin;
                double fieldVy = vx * sin + vy * cos;
                vx = fieldVx;
                vy = fieldVy;
            }

            double goalX = red ? RED_GOAL_X : BLUE_GOAL_X;
            double goalY = pose.y() > MIDLINE_Y ? TOP_GOAL_Y : BOTTOM_GOAL_Y;

            double aimX = goalX;
            double aimY = goalY;
            if (COMPENSATE) {
                aimX -= vx * TIME_OF_FLIGHT;
                aimY -= vy * TIME_OF_FLIGHT;
            }

            // same math as Turret.getError()/errorToServo(), just pointed at the virtual goal
            double angleToAim = Math.toDegrees(Math.atan2(aimY - pose.y(), aimX - pose.x()));
            double turretError = wrapDeg(angleToAim - Math.toDegrees(pose.heading()));
            double direction = Turret.SERVO_REVERSED ? -1 : 1;
            double servoPos = Range.clip(
                    Turret.SERVO_CENTER + direction * turretError / Turret.SERVO_RANGE_DEG,
                    0,
                    1
            );
            turretServo.setPosition(servoPos);

            boolean rpmGood = shooter.isRPMGood(TARGET_RPM - RPM_TOLERANCE, TARGET_RPM + RPM_TOLERANCE);
            boolean feeding = gamepad1.right_trigger > 0.5 && flywheelOn && (rpmGood || !REQUIRE_RPM);

            if (flywheelOn) {
                shooter.spinToRpm(TARGET_RPM);
            } else {
                shooter.stop();
            }

            if (feeding) {
                intake.setPowers(1.0, 1.0);
            } else if (gamepad1.left_bumper) {
                intake.setPowers(1.0, -0.5);
            } else {
                intake.setPowers(0, 0);
            }

            double speed = Math.hypot(vx, vy);
            double rawAngle = wrapDeg(Math.toDegrees(Math.atan2(goalY - pose.y(), goalX - pose.x()))
                    - Math.toDegrees(pose.heading()));

            telemetry.addLine("========== ROBOT ==========");
            telemetry.addData("X", "%.2f", pose.x());
            telemetry.addData("Y", "%.2f", pose.y());
            telemetry.addData("Heading", "%.2f°", Math.toDegrees(pose.heading()));
            telemetry.addData("Vel X", "%.2f", vx);
            telemetry.addData("Vel Y", "%.2f", vy);
            telemetry.addData("Speed", "%.2f", speed);

            telemetry.addLine("========== AIM ==========");
            telemetry.addData("Compensation", COMPENSATE ? "ON" : "OFF");
            telemetry.addData("Goal", "(%.1f, %.1f) %s", goalX, goalY, pose.y() > MIDLINE_Y ? "TOP" : "BOTTOM");
            telemetry.addData("Virtual Goal", "(%.1f, %.1f)", aimX, aimY);
            telemetry.addData("Distance", "%.2f", Math.hypot(goalX - pose.x(), goalY - pose.y()));
            telemetry.addData("Turret Error (no comp)", "%.2f°", rawAngle);
            telemetry.addData("Turret Error (used)", "%.2f°", turretError);
            telemetry.addData("Lead Angle", "%.2f°", wrapDeg(turretError - rawAngle));
            telemetry.addData("Servo Pos", "%.4f", servoPos);

            telemetry.addLine("========== SHOOTER ==========");
            telemetry.addData("Flywheel", flywheelOn ? "ON" : "OFF");
            telemetry.addData("Target RPM", TARGET_RPM);
            telemetry.addData("RPM 1", "%.0f", shooter.getRPM());
            telemetry.addData("RPM 2", "%.0f", shooter.getRPM2());
            telemetry.addData("RPM Good", rpmGood);
            telemetry.addData("Feeding", feeding);

            telemetry.update();
        }

        shooter.stop();
        intake.setPowers(0, 0);
    }

    private double wrapDeg(double deg) {
        deg = ((deg % 360) + 360) % 360;
        if (deg > 180) deg -= 360;
        return deg;
    }
}
