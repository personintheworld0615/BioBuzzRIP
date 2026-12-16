package org.firstinspires.ftc.teamcode.robot.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class Intake {

    private DcMotor intake;
    private DcMotor transfer;

    private Gamepad driver;
    private Gamepad operator;

    public static double transferIntake = 1.0;

    // Blocker servo positions

    public Intake(HardwareMap hardwareMap, Gamepad gamepad1, Gamepad gamepad2) {
        intake = hardwareMap.get(DcMotor.class, "intakeMotor");
        transfer = hardwareMap.get(DcMotor.class, "transferMotor");

        driver = gamepad1;
        operator = gamepad2;

        // Motor configuration
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public Command intake() {

        return Command.build()
                .setStart(() -> {
                    intake.setPower(1);
                    transfer.setPower(transferIntake);
                })
                .setExecute(() -> {
                    intake.setPower(1);
                    transfer.setPower(transferIntake);
                })
                .setPriority(30)
                .setDone(() -> operator.right_trigger <= 0.5)
                .setEnd(endCondition -> {
                    if (endCondition == EndCondition.NATURALLY) {
                        stop();
                    }
                })
                .requiring(this);
    }
    public Command intakemore() {

        return Command.build()
                .setStart(() -> {
                    intake.setPower(1);
                    transfer.setPower(0);
                })
                .setExecute(() -> {
                    intake.setPower(1);
                    transfer.setPower(0);
                })
                .setPriority(30)
                .setDone(() -> operator.rightBumperWasReleased())
                .setEnd(endCondition -> {
                    if (endCondition == EndCondition.NATURALLY) {
                        stop();
                    }
                })
                .requiring(this);
    }

    public Command reverse() {
        Command reverse = Command.build()
                .setStart(() -> {
                    intake.setPower(-1);
                    transfer.setPower(-1);
                })
                .setExecute(() -> {
                    intake.setPower(-1);
                    transfer.setPower(-1);
                })
                .setEnd(endCondition -> stop())
                .setPriority(50)
                .requiring(this);

        return reverse;
    }

    public void stop() {
        intake.setPower(0);
        transfer.setPower(0);
    }

    public void setPowers(double intake, double transfer) {
        this.intake.setPower(intake);
        this.transfer.setPower(transfer);
    }

    public void setIntakePower(double pwr) {
        this.intake.setPower(pwr);
    }

    public void setTransferpower(double pwr) {
        this.transfer.setPower(pwr);
    }

    public String getTelemetry() {
        return "Intake power: " + intake.getPower() + "\n"
                + "Transfer power: " + transfer.getPower();
    }
}