package org.firstinspires.ftc.teamcode.Opmodes.Testers;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.Util.Constants;
import org.firstinspires.ftc.teamcode.Util.MyTelem;
import org.firstinspires.ftc.teamcode.robot.subsystem.Shooter;

@Config
@Utility(name = "Shooter PIDF Tuner")
public class PIDTester extends LinearOpMode {

    public static int TARGET_RPM = 0;
    public static double p;
    public static double i;
    public static double d;
    public static double f;
    public static double intakePower = 0;
    public static double trasnferPower = 0;


    private Follower follower;
    private Shooter outtake;
    public DcMotorEx Shooter1, Shooter2, intakeMotor, transferMotor;

    @Override
    public void runOpMode() {
        f = Constants.kF;
        p = Constants.kP;
        MyTelem.init(telemetry);

        Shooter1 = hardwareMap.get(DcMotorEx.class, "Shooter1");
        Shooter2 = hardwareMap.get(DcMotorEx.class, "Shooter2");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        outtake = new Shooter(hardwareMap,null,true);
        Shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
        Shooter2.setDirection(DcMotorSimple.Direction.REVERSE);
        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        MyTelem.addData("INIT", 0);
        MyTelem.update();

        waitForStart();

        while (opModeIsActive()) {
            outtake.setPIDFConstants(p, i, d, f);
            outtake.spinToRpm(TARGET_RPM);
            intakeMotor.setPower(intakePower);
            transferMotor.setPower(trasnferPower);
            MyTelem.addData("Target RPM", TARGET_RPM);
            MyTelem.addData("Actual RPM motor 1", outtake.getRPM());
            MyTelem.addData("Error RPM motor 1", TARGET_RPM - outtake.getRPM());
            MyTelem.addData("Actual RPM motor 2", outtake.getRPM2());
            MyTelem.addData("Error RPM motor 2", TARGET_RPM - outtake.getRPM2());
            MyTelem.update();
        }
    }
}
