//package org.firstinspires.ftc.teamcode.Opmodes.Testers;
//
//
//
//import com.acmerobotics.dashboard.config.Config;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.math.Pose;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.Servo;
//
//import org.firstinspires.ftc.teamcode.pedro.Constants;
//import org.firstinspires.ftc.teamcode.robot.subsystem.Shooter;
//
//@Config
//@TeleOp(name = "Turret ServoTester", group = "Testers")
//public class TurretServoTester extends LinearOpMode {
//
//    // =========================
//    // DASHBOARD CONFIG
//    // =========================
//
//    public static double INTAKE_POWER = 0.0;
//    public static double TRANSFER_POWER = 0.0;
//    public static double shooterRPM = 0.0;
//
//    // =========================
//    // TURRET CONFIG
//    // =========================
//
//    // Enable individual servo control
//    public static boolean INDIVIDUAL_TURRET_CONTROL = false;
//
//    // Shared position (used when individual control is disabled)
//    public static double TURRET_POSITION = 0.5;
//
//    // Individual positions
//    public static double TURRET1_POSITION = 0.5;
//    public static double TURRET2_POSITION = 0.5;
//
//    // Reverse servo directions independently
//    public static boolean REVERSE_TURRET1 = false;
//    public static boolean REVERSE_TURRET2 = false;
//
//    // Reverse the input position (0.0 becomes 1.0, etc.)
//    public static boolean REVERSE_TURRET1_POSITION = false;
//    public static boolean REVERSE_TURRET2_POSITION = false;
//
//    // =========================
//    // OTHER SERVOS
//    // =========================
//
//    public static double HOOD_SERVO_POWER = 0.5;
//    public static double FLOWER_SERVO_POWER = 0.5;
//
//    // =========================
//    // MOTORS
//    // =========================
//
//    private DcMotor intakeMotor;
//    private DcMotor transferMotor;
//    private DcMotor shooterMotor1;
//    private DcMotor shooterMotor2;
//
//    // =========================
//    // SERVOS
//    // =========================
//
//    private Servo turret1;
//    private Servo turret2;
//    private Servo flower1;
//
//    private Shooter shooter;
//
//    @Override
//    public void runOpMode() {
//
//        // =========================
//        // HARDWARE MAPPING
//        // =========================
//
//
//        turret1 = hardwareMap.get(Servo.class, "turret1");
//        turret2 = hardwareMap.get(Servo.class, "turret2");
//
//        // =========================
//        // PEDRO / SHOOTER
//        // =========================
//
//        Follower follower = Constants.create(hardwareMap);
//        follower.setPose(new Pose(70.75, 70.75, 0));
//
//        shooter = new Shooter(hardwareMap, follower, true);
//
//        // =========================
//        // BRAKE BEHAVIOR
//        // =========================
//
//        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//
//        shooterMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
//        shooterMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
//
//        // =========================
//        // MOTOR DIRECTIONS
//        // =========================
//
//        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
//        shooterMotor1.setDirection(DcMotorSimple.Direction.FORWARD);
//        shooterMotor2.setDirection(DcMotorSimple.Direction.REVERSE);
//        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
//
//        telemetry.addLine("Bot Tester Initialized");
//        telemetry.addLine("Waiting for start...");
//        telemetry.update();
//
//        waitForStart();
//
//        // =========================
//        // MAIN LOOP
//        // =========================
//
//        while (opModeIsActive()) {
//
//            // Motors
//            intakeMotor.setPower(INTAKE_POWER);
//            transferMotor.setPower(TRANSFER_POWER);
//
//            shooter.spinToRpm(shooterRPM);
//
//            // =========================
//            // TURRET CONTROL
//            // =========================
//
//            double turret1Target;
//            double turret2Target;
//
//            if (INDIVIDUAL_TURRET_CONTROL) {
//                turret1Target = TURRET1_POSITION;
//                turret2Target = TURRET2_POSITION;
//            } else {
//                turret1Target = TURRET_POSITION;
//                turret2Target = TURRET_POSITION;
//            }
//
//            // Reverse position independently if requested
//            if (REVERSE_TURRET1_POSITION) {
//                turret1Target = 1.0 - turret1Target;
//            }
//
//            if (REVERSE_TURRET2_POSITION) {
//                turret2Target = 1.0 - turret2Target;
//            }
//
//            // Apply servo direction independently
//            turret1.setDirection(
//                    REVERSE_TURRET1
//                            ? Servo.Direction.REVERSE
//                            : Servo.Direction.FORWARD
//            );
//
//            turret2.setDirection(
//                    REVERSE_TURRET2
//                            ? Servo.Direction.REVERSE
//                            : Servo.Direction.FORWARD
//            );
//
//            turret1.setPosition(turret1Target);
//            turret2.setPosition(turret2Target);
//
//            // =========================
//            // OTHER SERVOS
//            // =========================
//
//            flower1.setPosition(FLOWER_SERVO_POWER);
//
//            // =========================
//            // TELEMETRY
//            // =========================
//
//            telemetry.addData("Intake Power", INTAKE_POWER);
//            telemetry.addData("Transfer Power", TRANSFER_POWER);
//
//            telemetry.addData("Shooter Target RPM", shooterRPM);
//            telemetry.addData("Shooter 1 Power", shooterMotor1.getPower());
//            telemetry.addData("Shooter 2 Power", shooterMotor2.getPower());
//
//            telemetry.addLine("--- TURRET ---");
//
//            telemetry.addData("Individual Control", INDIVIDUAL_TURRET_CONTROL);
//            telemetry.addData("Turret 1 Target", turret1Target);
//            telemetry.addData("Turret 2 Target", turret2Target);
//
//            telemetry.addData("Turret 1 Reversed", REVERSE_TURRET1);
//            telemetry.addData("Turret 2 Reversed", REVERSE_TURRET2);
//
//            telemetry.addData("Turret 1 Position Reversed", REVERSE_TURRET1_POSITION);
//            telemetry.addData("Turret 2 Position Reversed", REVERSE_TURRET2_POSITION);
//
//            telemetry.addData("Flower Position", FLOWER_SERVO_POWER);
//
//            telemetry.update();
//        }
//
//        // =========================
//        // STOP MOTORS
//        // =========================
//
//        intakeMotor.setPower(0);
//        transferMotor.setPower(0);
//        shooterMotor1.setPower(0);
//        shooterMotor2.setPower(0);
//    }
//}
