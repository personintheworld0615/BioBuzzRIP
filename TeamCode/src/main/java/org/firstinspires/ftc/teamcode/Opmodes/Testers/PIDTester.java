
package org.firstinspires.ftc.teamcode.Opmodes.Testers;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Util.Constants;

import java.util.List;

@Config
@Utility(name = "Shooter PIDF Tuner")
public class PIDTester extends LinearOpMode {

    // =========================
    // DASHBOARD CONFIG
    // =========================

    public static double TARGET_RPM = 3200;

    public static double INTAKE_POWER = 0.0;
    public static double TRANSFER_POWER = 0.0;

    // If nonzero, overrides BOTH intake and transfer.
    public static double INTAKE_DOUBLE = 0.0;

    public static double BLOCKER_POSITION = 0.60;
    public static double TURRET_SERVO_POWER = 0.5;

    // =========================
    // SHOOTER SETTINGS
    // =========================

    public static double kP = Constants.kP;
    public static double kI = 0.0;
    public static double kF = Constants.kF;

    public static double kF_INTAKE = 0.00018;

    // =========================
    // TOGGLES
    // =========================

    public static boolean USE_BANG_BANG = true;
    public static boolean USE_INTAKE_KF = true;
    public static boolean USE_VOLTAGE_COMP = false;

    // =========================
    // BANG-BANG SETTINGS
    // =========================

    public static double BANG_BANG_THRESHOLD = 160.0;

    // =========================
    // VOLTAGE SETTINGS
    // =========================

    public static double NOMINAL_VOLTAGE = 12.0;

    // =========================
    // PIDF SETTINGS
    // =========================

    public static double MAX_INTEGRAL = 0.20;

    // =========================
    // HARDWARE
    // =========================

    private DcMotorEx intakeMotor;
    private DcMotorEx transferMotor;

    private DcMotorEx shooterMotor1;
    private DcMotorEx shooterMotor2;

    private Servo turret1;
    private Servo turret2;
    private Servo blocker;

    private VoltageSensor voltageSensor;

    private List<LynxModule> hubs;

    // =========================
    // TIMING / DIAGNOSTICS
    // =========================

    private final ElapsedTime spinupTimer = new ElapsedTime();

    private double lastTarget = 0;

    private double spinupTimeMs = -1;
    private double maxRPM = 0;

    // =========================
    // CONTROLLER
    // =========================

    private final SimplePIDF pidf = new SimplePIDF();

    private double currentPower = 0;
    private double voltageScale = 1.0;

    private boolean bangBangActive = false;

    @Override
    public void runOpMode() {

        // =========================
        // HARDWARE MAPPING
        // =========================

        intakeMotor = hardwareMap.get(
                DcMotorEx.class, "intakeMotor");

        transferMotor = hardwareMap.get(
                DcMotorEx.class, "transferMotor");

        shooterMotor1 = hardwareMap.get(
                DcMotorEx.class, "Shooter1");

        shooterMotor2 = hardwareMap.get(
                DcMotorEx.class, "Shooter2");

        turret1 = hardwareMap.get(
                Servo.class, "turret1");

        turret2 = hardwareMap.get(
                Servo.class, "turret2");

        blocker = hardwareMap.get(
                Servo.class, "blocker");

        // =========================
        // HUBS
        // =========================

        hubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(
                    LynxModule.BulkCachingMode.MANUAL);
        }

        // =========================
        // VOLTAGE SENSOR
        // =========================

        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            voltageSensor = sensor;
            break;
        }

        // =========================
        // MOTOR CONFIGURATION
        // =========================

        intakeMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        transferMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        shooterMotor1.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        shooterMotor2.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        transferMotor.setDirection(
                DcMotorSimple.Direction.REVERSE);

        intakeMotor.setDirection(
                DcMotorSimple.Direction.FORWARD);

        shooterMotor1.setDirection(
                DcMotorSimple.Direction.FORWARD);

        shooterMotor2.setDirection(
                DcMotorSimple.Direction.FORWARD);

        // =========================
        // SHOOTER ENCODERS
        // =========================

        shooterMotor1.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        shooterMotor2.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        shooterMotor1.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterMotor2.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // =========================
        // DASHBOARD TELEMETRY
        // =========================

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry());

        telemetry.addLine("PID Tester Initialized");
        telemetry.addLine("Dashboard controls enabled");
        telemetry.update();

        waitForStart();

        spinupTimer.reset();

        try {

            while (opModeIsActive()) {

                // =========================
                // BULK CACHE
                // =========================

                for (LynxModule hub : hubs) {
                    hub.clearBulkCache();
                }

                // =========================
                // DASHBOARD INPUTS
                // =========================

                double targetRPM = Math.max(0, TARGET_RPM);

                double intakePower;
                double transferPower;

                if (INTAKE_DOUBLE != 0) {
                    intakePower = INTAKE_DOUBLE;
                    transferPower = INTAKE_DOUBLE;
                } else {
                    intakePower = INTAKE_POWER;
                    transferPower = TRANSFER_POWER;
                }

                intakePower = Range.clip(intakePower, -1, 1);
                transferPower = Range.clip(transferPower, -1, 1);

                boolean intaking =
                        Math.abs(intakePower) > 0.05
                                || Math.abs(transferPower) > 0.05;

                // =========================
                // TARGET CHANGE
                // =========================

                if (Math.abs(targetRPM - lastTarget) > 0.5) {

                    pidf.reset();
                    spinupTimer.reset();

                    spinupTimeMs = -1;
                    maxRPM = 0;

                    bangBangActive = false;

                    lastTarget = targetRPM;
                }

                // =========================
                // SHOOTER RPM
                // =========================

                double rpm1 = getRPM(shooterMotor1);
                double rpm2 = getRPM(shooterMotor2);

                double avgRPM = (rpm1 + rpm2) / 2.0;

                // =========================
                // VOLTAGE COMPENSATION
                // =========================

                double voltage = NOMINAL_VOLTAGE;

                if (voltageSensor != null) {
                    voltage = voltageSensor.getVoltage();
                }

                voltageScale = 1.0;

                if (USE_VOLTAGE_COMP && voltage > 0) {
                    voltageScale = Range.clip(
                            NOMINAL_VOLTAGE / voltage,
                            0.80,
                            1.30);
                }

                // =========================
                // INTAKE kF
                // =========================

                double activeKF = kF;

                if (USE_INTAKE_KF && intaking) {
                    activeKF = kF_INTAKE;
                }

                // =========================
                // SHOOTER CONTROL
                // =========================

                if (targetRPM <= 0) {

                    currentPower = 0;

                    shooterMotor1.setPower(0);
                    shooterMotor2.setPower(0);

                    bangBangActive = false;

                } else {

                    double error = targetRPM - avgRPM;

                    boolean shouldBangBang =
                            USE_BANG_BANG
                                    && avgRPM < targetRPM - BANG_BANG_THRESHOLD;

                    bangBangActive = shouldBangBang;

                    if (bangBangActive) {

                        // Full power while sufficiently below target.
                        currentPower = 1.0;

                        pidf.reset();

                    } else {

                        // PIDF control near target.
                        // Voltage compensation scales ONLY kF.
                        currentPower = pidf.calculate(
                                avgRPM,
                                targetRPM,
                                kP,
                                kI,
                                activeKF,
                                voltageScale);
                    }

                    currentPower = Range.clip(
                            currentPower, 0, 1);

                    shooterMotor1.setPower(currentPower);
                    shooterMotor2.setPower(currentPower);
                }

                // =========================
                // INTAKE / TRANSFER
                // =========================

                intakeMotor.setPower(intakePower);
                transferMotor.setPower(transferPower);

                // =========================
                // SERVOS
                // =========================

                turret1.setPosition(
                        Range.clip(TURRET_SERVO_POWER, 0, 1));

                turret2.setPosition(
                        Range.clip(TURRET_SERVO_POWER, 0, 1));

                blocker.setPosition(
                        Range.clip(BLOCKER_POSITION, 0, 1));

                // =========================
                // SPIN-UP TIME
                // =========================

                if (targetRPM > 0) {

                    maxRPM = Math.max(maxRPM, avgRPM);

                    if (spinupTimeMs < 0 && avgRPM >= targetRPM) {
                        spinupTimeMs = spinupTimer.milliseconds();
                    }
                }

                // =========================
                // TELEMETRY
                // =========================

                telemetry.addData("Target RPM", targetRPM);
                telemetry.addData("Average RPM", avgRPM);

                telemetry.addData("Spin-Up Time (ms)",
                        spinupTimeMs >= 0
                                ? Math.round(spinupTimeMs)
                                : "Measuring...");

                telemetry.addData("Maximum Overshoot (RPM)",
                        targetRPM > 0
                                ? Math.max(0, maxRPM - targetRPM)
                                : 0);

                telemetry.addData("Shooter Power", currentPower);

                telemetry.addData("Bang-Bang Active", bangBangActive);

                telemetry.addData("Intake Power", intakePower);
                telemetry.addData("Transfer Power", transferPower);

                telemetry.addData("Blocker Position", blocker.getPosition());
                telemetry.addData("Turret Position", turret1.getPosition());

                telemetry.addData("Active kF", activeKF);
                telemetry.addData("Voltage", voltage);
                telemetry.addData("Voltage Scale", voltageScale);
                telemetry.addData("Effective kF", activeKF * voltageScale);

                telemetry.update();
            }

        } finally {

            intakeMotor.setPower(0);
            transferMotor.setPower(0);

            shooterMotor1.setPower(0);
            shooterMotor2.setPower(0);
        }
    }

    // =========================
    // RPM CONVERSION
    // =========================

    private double getRPM(DcMotorEx motor) {
        return Math.abs(motor.getVelocity() * 2.14);
    }

    // =========================
    // PIDF
    // =========================

    private static class SimplePIDF {

        private double integral = 0;
        private double lastTarget = 0;

        private final ElapsedTime timer = new ElapsedTime();

        SimplePIDF() {
            timer.reset();
        }

        public double calculate(
                double currentRPM,
                double targetRPM,
                double kp,
                double ki,
                double kf,
                double voltageScale) {

            double dt = timer.seconds();
            timer.reset();

            if (dt <= 0 || dt > 0.1) {
                dt = 0.02;
            }

            if (Math.abs(targetRPM - lastTarget) > 100) {
                integral = 0;
            }

            lastTarget = targetRPM;

            double error = targetRPM - currentRPM;

            double p = kp * error;

            // Voltage compensation applies ONLY to feedforward.
            double f = kf * targetRPM * voltageScale;

            double candidateIntegral =
                    integral + ki * error * dt;

            candidateIntegral = Range.clip(
                    candidateIntegral,
                    -MAX_INTEGRAL,
                    MAX_INTEGRAL);

            double candidateOutput =
                    p + f + candidateIntegral;

            // Anti-windup
            if (!(
                    (candidateOutput > 1 && error > 0)
                            || (candidateOutput < 0 && error < 0)
            )) {
                integral = candidateIntegral;
            }

            return p + f + integral;
        }

        public void reset() {
            integral = 0;
            lastTarget = 0;
            timer.reset();
        }
    }
}
