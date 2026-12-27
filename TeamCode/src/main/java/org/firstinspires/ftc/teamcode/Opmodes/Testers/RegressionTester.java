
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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystem.Turret;

@Config
@TeleOp(name = "Regression Tester", group = "Testers")
public class RegressionTester extends LinearOpMode {

    // =========================
    // DASHBOARD CONFIG
    // =========================

    public static double INTAKE_POWER = 0.0;
    public static double TRANSFER_POWER = 0.0;
    public static double shooterRPM = 0.0;

    // 0.12 = closed (intake), 0.34 = open (shoot)
    public static double BLOCKER_POSITION = 0.12;

    // Added to the auto-tracked turret position (servo units, 0-1)
    public static double TURRET_OFFSET = 0.0;

    // =========================
    // MOTORS
    // =========================

    private DcMotor intakeMotor;
    private DcMotor transferMotor;
    private DcMotor shooterMotor1;
    private DcMotor shooterMotor2;

    // =========================
    // SERVOS
    // =========================

    private Servo blocker;
    private Servo turretServo1;
    private Servo turretServo2;

    private Shooter shooter;
    private Turret turret;

    @Override
    public void runOpMode() {


        // =========================
        // HARDWARE MAPPING
        // =========================

        intakeMotor = hardwareMap.get(DcMotor.class,    "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        shooterMotor1 = hardwareMap.get(DcMotor.class, "Shooter1");
        shooterMotor2 = hardwareMap.get(DcMotor.class, "Shooter2");

        blocker = hardwareMap.get(Servo.class, "blocker");
        turretServo1 = hardwareMap.get(Servo.class, "turret1");
        turretServo2 = hardwareMap.get(Servo.class, "turret2");

        // =========================
        // BRAKE BEHAVIOR
        // =========================

        Follower follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(70.75, 70.75, 0));

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        shooter = new Shooter(hardwareMap, follower, true);
        turret = new Turret(follower, hardwareMap);

        // =========================
        // MOTOR DIRECTIONS
        // =========================

        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor1.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor2.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );
        telemetry.addLine("Regression Tester Initialized");
        telemetry.addLine("Waiting for start...");
        telemetry.update();

        waitForStart();


        while (opModeIsActive()) {
            // Needed so the turret tracks the robot's real pose
            follower.update();

            // Motors
            intakeMotor.setPower(INTAKE_POWER);
            transferMotor.setPower(TRANSFER_POWER);
            shooter.spinToRpm(shooterRPM);

            // Turret auto tracking
            double terror = turret.getTurretAutoAlignError();
            double turretPosition = Range.clip(terror + TURRET_OFFSET, 0, 1);
            turretServo1.setPosition(turretPosition);
            turretServo2.setPosition(turretPosition);

            // Blocker Servo
            blocker.setPosition(BLOCKER_POSITION);

            // =========================
            // TELEMETRY
            // =========================

            telemetry.addData("Intake Power", INTAKE_POWER);
            telemetry.addData("Transfer Power", TRANSFER_POWER);
            telemetry.addData("Target RPM", shooter.getTargetRpm());
            telemetry.addData("Avg RPM", shooter.getAverageRPM());
            telemetry.addData("Robot Pose", shooter.getPose());
            telemetry.addData("RPM Error", shooter.getTargetRpm() - shooter.getAverageRPM());
            telemetry.addData("Shooter 1 rpm", shooter.getRPM());
            telemetry.addData("Shooter 2 rpm", shooter.getRPM2());
            telemetry.addData("Shooter 1 power", shooterMotor1.getPower());
            telemetry.addData("Shooter 2 power", shooterMotor2.getPower());
            telemetry.addData("Blocker", BLOCKER_POSITION);
            telemetry.addData("acc blocker posi", blocker.getPosition());
            telemetry.addData("Robot Distance", shooter.getDitance());
            telemetry.addLine(turret.getTelemetry());
            telemetry.addData("Turret Offset", TURRET_OFFSET);
//            telemetry.addData("Turret pos w/ offset", turretPosition);

            telemetry.update();
        }

        // =========================
        // STOP MOTORS
        // =========================

        intakeMotor.setPower(0);
        transferMotor.setPower(0);
        shooterMotor1.setPower(0);
        shooterMotor2.setPower(0);
    }
}
