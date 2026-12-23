
package org.firstinspires.ftc.teamcode.Opmodes.Testers;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystem.Turret;

@Config
@TeleOp(name = "Regression Tester", group = "Testers")
public class RegressionTester extends LinearOpMode {

    // =====================================
    // DASHBOARD CONFIG
    // =====================================

    // Starting pose
    public static double START_X = 70.75;
    public static double START_Y = 70.75;
    public static double START_HEADING = 0;

    // Motors
    public static double INTAKE_POWER = 0.0;

    public static double INTAKE_DOUBLE = 0.0;
    public static double TRANSFER_POWER = 0.0;

    // Shooter
    public static double SHOOTER_RPM = 0.0;

    // Turret
    public static boolean TURRET_AIM = false;
    public static double TURRET_GOAL_X_OFFSET = 0.0;

    // =====================================
    // HARDWARE
    // =====================================

    private DcMotor intakeMotor;
    private DcMotor transferMotor;

    private Follower follower;
    private Shooter shooter;
    private Turret turret;

    @Override
    public void runOpMode() {

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        // =====================================
        // HARDWARE MAPPING
        // =====================================

        intakeMotor = hardwareMap.get(
                DcMotor.class, "intakeMotor"
        );

        transferMotor = hardwareMap.get(
                DcMotor.class, "transferMotor"
        );

        // =====================================
        // PEDRO PATHING
        // =====================================

        follower = Constants.create(hardwareMap);

        follower.setPose(new Pose(
                START_X,
                START_Y,
                START_HEADING
        ));

        // =====================================
        // SUBSYSTEMS
        // =====================================

        shooter = new Shooter(hardwareMap, follower, true);
        turret = new Turret(follower, hardwareMap);

        // =====================================
        // MOTOR CONFIGURATION
        // =====================================

        intakeMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        transferMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        intakeMotor.setDirection(
                DcMotorSimple.Direction.FORWARD
        );

        transferMotor.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        // =====================================
        // INITIALIZATION
        // =====================================

        telemetry.addLine("Regression Tester Initialized");
        telemetry.addLine("Waiting for start...");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // =====================================
        // MAIN LOOP
        // =====================================

        while (opModeIsActive()) {

            // Update localization
            follower.update();

            // =====================================
            // INTAKE AND TRANSFER
            // =====================================

            intakeMotor.setPower(INTAKE_POWER);
            transferMotor.setPower(TRANSFER_POWER);

            intakeMotor.setPower(INTAKE_DOUBLE);
            transferMotor.setPower(INTAKE_DOUBLE);

            // =====================================
            // SHOOTER
            // =====================================

            shooter.spinToRpm(SHOOTER_RPM);

            double currentRPM = shooter.getRPM();

            // =====================================
            // TURRET
            // =====================================

            if (TURRET_AIM) {

                turret.targetToGoal(TURRET_GOAL_X_OFFSET);

            } else {

                turret.targetToGoal();

            }

            // =====================================
            // TELEMETRY
            // =====================================

            telemetry.addLine("===== ROBOT POSITION =====");

            telemetry.addData(
                    "Robot X", "%.2f", follower.pose().x()
            );

            telemetry.addData(
                    "Robot Y", "%.2f", follower.pose().y()
            );

            telemetry.addData(
                    "Heading", "%.2f", follower.pose().heading()
            );

            telemetry.addLine("===== TURRET =====");

            telemetry.addData(
                    "Turret Aim Enabled", TURRET_AIM
            );

            telemetry.addData(
                    "Goal X Offset", "%.2f inches",
                    TURRET_GOAL_X_OFFSET
            );

            telemetry.addData(
                    "Adjusted Goal X", "%.2f",
                    58 + TURRET_GOAL_X_OFFSET
            );

            telemetry.addLine("===== SHOOTER =====");

            telemetry.addData(
                    "Target RPM", SHOOTER_RPM
            );

            telemetry.addData(
                    "Current RPM", "%.1f", currentRPM
            );

            telemetry.addLine("===== MOTORS =====");

            telemetry.addData(
                    "Intake Power", INTAKE_POWER
            );

            telemetry.addData(
                    "Transfer Power", TRANSFER_POWER
            );

            telemetry.update();
        }

        // =====================================
        // STOP MOTORS
        // =====================================

        intakeMotor.setPower(0);
        transferMotor.setPower(0);
    }
}
