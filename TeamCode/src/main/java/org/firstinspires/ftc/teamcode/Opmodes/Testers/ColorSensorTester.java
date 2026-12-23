
package org.firstinspires.ftc.teamcode.Opmodes.Testers;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Config
@TeleOp(name = "Color Sensor Tester", group = "Testers")
public class ColorSensorTester extends LinearOpMode {

    // =========================
    // DASHBOARD CONFIG
    // =========================

    public static double INTAKE_POWER = 0.0;
    public static double TRANSFER_POWER = 0.0;

    // Runs intake and transfer at the same power
    // If nonzero, overrides individual powers
    public static double INTAKE_DOUBLE = 0.0;

    public static double BLOCKER_POSITION = 0.5;

    // =========================
    // HARDWARE
    // =========================

    private DcMotor intakeMotor;
    private DcMotor transferMotor;

    private Servo blocker;

    private ColorSensor colorSensor;
    private DistanceSensor distanceSensor;

    @Override
    public void runOpMode() {

        // Hardware mapping
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");

        blocker = hardwareMap.get(Servo.class, "blocker");

        colorSensor = hardwareMap.get(ColorSensor.class, "colorSensor");
        distanceSensor = hardwareMap.get(DistanceSensor.class, "colorSensor");

        // Directions
        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        transferMotor.setDirection(DcMotor.Direction.REVERSE);

        // Brake behavior
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        telemetry.addLine("Color Sensor Tester Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // =========================
            // MOTOR CONTROL
            // =========================

            if (INTAKE_DOUBLE != 0) {
                intakeMotor.setPower(INTAKE_DOUBLE);
                transferMotor.setPower(INTAKE_DOUBLE);
            } else {
                intakeMotor.setPower(INTAKE_POWER);
                transferMotor.setPower(TRANSFER_POWER);
            }

            // =========================
            // BLOCKER
            // =========================

            blocker.setPosition(BLOCKER_POSITION);

            // =========================
            // COLOR SENSOR
            // =========================

            int red = colorSensor.red();
            int green = colorSensor.green();
            int blue = colorSensor.blue();
            int alpha = colorSensor.alpha();

            double distance = distanceSensor.getDistance(DistanceUnit.CM);

            String detectedColor = "UNKNOWN";

            if (distance < 5) {
                if (red > blue * 1.5 && red > green * 1.3) {
                    detectedColor = "RED";
                } else if (blue > red * 1.5 && blue > green * 1.2) {
                    detectedColor = "BLUE";
                } else if (red > blue && green > blue
                        && red > 30 && green > 30) {
                    detectedColor = "YELLOW";
                }
            }

            // =========================
            // TELEMETRY
            // =========================

            telemetry.addLine("===== COLOR SENSOR =====");

            telemetry.addData("Detected Color", detectedColor);
            telemetry.addData("Distance (cm)", distance);

            telemetry.addData("Red", red);
            telemetry.addData("Green", green);
            telemetry.addData("Blue", blue);
            telemetry.addData("Alpha", alpha);

            telemetry.addLine("===== MOTORS =====");

            telemetry.addData("Intake Power", intakeMotor.getPower());
            telemetry.addData("Transfer Power", transferMotor.getPower());
            telemetry.addData("Intake Double", INTAKE_DOUBLE);

            telemetry.addLine("===== BLOCKER =====");

            telemetry.addData("Blocker Position", blocker.getPosition());

            telemetry.update();
        }

        // =========================
        // STOP
        // =========================

        intakeMotor.setPower(0);
        transferMotor.setPower(0);
    }
}
