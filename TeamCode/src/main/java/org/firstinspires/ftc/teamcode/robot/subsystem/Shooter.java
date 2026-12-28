package org.firstinspires.ftc.teamcode.robot.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.util.InterpLUT;
import org.firstinspires.ftc.teamcode.Util.Constants;
import org.firstinspires.ftc.teamcode.Util.PIDFController;

@Config
public class Shooter {



    // ---------------- DASHBOARD TUNING ----------------


    public static boolean USE_BANG_BANG = true;
    public static double BANG_BANG_THRESHOLD = 200;

    public static double RPM_TOLERANCE = 75;
    private final InterpLUT lut = new InterpLUT();
    // Voltage compensation
    public static boolean USE_VOLTAGE_COMP = true;
    public static double NOMINAL_VOLTAGE = 12.0;

    private final DcMotorEx shooter1;
    private final DcMotorEx shooter2;

    private final Follower follower;
    private final boolean redAlliance;

    private final PIDFController pidf;

    private final VoltageSensor voltageSensor;

    private double targetRPM = 0;
    private double rpmOffset = 0;

    private final Pose redTopGoal = new Pose(58, 86);
    private final Pose redBottomGoal = new Pose(58, 55);

    private final Pose blueTopGoal = new Pose(82, 86);
    private final Pose blueBottomGoal = new Pose(82, 55);

    public Shooter(
            HardwareMap hardwareMap,
            Follower follower,
            boolean redAlliance
    ) {
        this.follower = follower;
        this.redAlliance = redAlliance;

        // Distance to goal (in) -> RPM
        lut.add(0,0);
        lut.add(37,3025);
        lut.add(39,3025);
        lut.add(47,3100);
        lut.add(53,3175);
        lut.add(59.5,3250);
        lut.add(69, 3350);
        lut.add(72,3385);
        lut.add(75, 3400);
        lut.add(1000000000, 5000);
        lut.createLUT();

        shooter1 = hardwareMap.get(DcMotorEx.class, "Shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "Shooter2");

        shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter2.setDirection(DcMotorSimple.Direction.FORWARD);

        shooter1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Voltage sensor
        VoltageSensor sensor = null;

        for (VoltageSensor voltage : hardwareMap.voltageSensor) {
            sensor = voltage;
            break;
        }

        voltageSensor = sensor;
//46
        pidf = new PIDFController(Constants.kP, Constants.kF);
    }

    // ---------------- RPM ----------------

    public double getRPM() {
        return Math.abs(shooter1.getVelocity() * 2.14);
    }

    public double getRPM2() {
        return Math.abs(shooter2.getVelocity() * 2.14);
    }

    public double getAverageRPM() {
        return (getRPM() + getRPM2()) / 2.0;
    }

    public double getTargetRpm() {
        return targetRPM;
    }

    // ---------------- DISTANCE ----------------

    public double getDitance() {
        if (follower == null) {
            return 0;
        }

        Pose robotPose = follower.pose();

        Pose goal;

        if (true) {
            goal = robotPose.y() > 70
                    ? redTopGoal
                    : redBottomGoal;
        }

        double dx = goal.x() - robotPose.x();
        double dy = goal.y() - robotPose.y();

        return Math.hypot(dx, dy);
    }

    public Pose getPose(){
        if (follower == null) {
            return new Pose(0,0,0);
        }

        Pose robotPose = follower.pose();
        return robotPose;
    }

    // ---------------- RPM OFFSET ----------------

    public void offincrease() {
        rpmOffset += 25;
    }

    public void offdecrease() {
        rpmOffset -= 25;
    }

    public void offreset() {
        rpmOffset = 0;
    }

    // ---------------- SPIN METHODS ----------------

    public void consantSpinToRpm() {
        //defualt
        spinToRpm(3100 + rpmOffset);
    }

    public void spinToRpm(double rpm) {
        targetRPM = rpm+rpmOffset;
        updateShooter();
    }

    public void spinToRpm(){
        targetRPM = lut.get(getDitance()) + rpmOffset;
        updateShooter();
    }

    // ---------------- VOLTAGE COMPENSATION ----------------

    private double getVoltageScale() {

        if (!USE_VOLTAGE_COMP || voltageSensor == null) {
            return 1.0;
        }

        double voltage = voltageSensor.getVoltage();

        if (voltage <= 0) {
            return 1.0;
        }

        return Range.clip(
                NOMINAL_VOLTAGE / voltage,
                0.80,
                1.30
        );
    }

    // ---------------- SHOOTER CONTROL ----------------

    private void updateShooter() {

        if (targetRPM <= 0) {
            setPower(0);
            return;
        }

        double averageRPM = getAverageRPM();

        // Bang-bang control during spin-up
        if (USE_BANG_BANG &&
                averageRPM < targetRPM - BANG_BANG_THRESHOLD) {

            setPower(1.0);
            return;
        }

        // Voltage compensation applies to feedforward
        double voltageScale = getVoltageScale();

        double power = pidf.calculate(
                averageRPM,
                targetRPM,
                voltageScale
        );

        setPower(power);
    }

    private void setPower(double power) {
        power = Range.clip(power, 0, 1);

        shooter1.setPower(power);
        shooter2.setPower(power);
    }

    // ---------------- RPM READY CHECK ----------------

    public boolean isRPMGood() {
        if (targetRPM <= 0) {
            return false;
        }

        return isRPMGood(
                targetRPM - RPM_TOLERANCE,
                targetRPM + RPM_TOLERANCE
        );
    }

    public boolean isRPMGood(double lowRPM, double highRPM) {

        boolean motor1Ready =
                getRPM() >= lowRPM && getRPM() <= highRPM;

        boolean motor2Ready =
                getRPM2() >= lowRPM && getRPM2() <= highRPM;

        return motor1Ready && motor2Ready;
    }

    // ---------------- STOP ----------------

    public void stop() {
        targetRPM = 0;
        setPower(0);
    }
}