
package org.firstinspires.ftc.teamcode.robot.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.util.InterpLUT;

@Config
public class Turret {
    Servo servo;
    Servo servo1;

    Follower follower;

    Pose goal;
    Pose topGoal;
    Pose bottomGoal;

    public static double SERVO_CENTER = 0.5;
    public static double SERVO_RANGE_DEG = 330;
    public static boolean SERVO_REVERSED = false;
    public static double AIM_TOLERANCE_DEG = 0.01;
    public static double ADJUST_STEP = 0.02;

    // Driver trim added to every turret position (servo units)
    private double adjustment = 0;

    InterpLUT lut;
    // YO YOU GOTTA PASS IN HARDWAREMAP
    public Turret(Follower follower, HardwareMap hw) {
        this.follower = follower;
        servo = hw.get(Servo.class, "turret1");
        servo1 = hw.get(Servo.class, "turret2");

        topGoal = new Pose(58, 87);
        bottomGoal = new Pose(58, 55);
        lut = new InterpLUT();
        // add interpoelated lookup table its gonna make ti easier

    }

    public void targetToGoal() {
        double error = getError();
        double ticks = errorToServo(error);
        servo.setPosition(ticks);
        servo1.setPosition(ticks);

    }


    public double getTurretAutoAlignError(){
        return errorToServo(getError());
    }

    private double errorToServo(double error) {
        // this part is the only thing im not confident on
        double direction = SERVO_REVERSED ? -1 : 1;
        double ticks = Range.clip(
                SERVO_CENTER + direction * error / SERVO_RANGE_DEG + adjustment,
                0,
                1
        );
        return ticks;
    }


    public double getAimAngleDeg() {
        return getError();
    }

    public double getServoPosition() {
        return servo.getPosition();
    }

    public String getTelemetry() {
        double error = getError();
        return "Turret pos: " + servo.getPosition() + "\n"
                + "Turret target: " + errorToServo(error) + "\n"
                + "Turret error: " + error + "\n"
                + "Turret adjust: " + adjustment;
    }

    private double getError() {
        double angleToGoal = getAngleRequired();

        Pose currentPose = follower.pose();
        double heading = radtoDegrees(currentPose.heading());

        double error = angleToGoal - heading;

        if (error > 180) {
            error -= 360;
        }

        if (error < -180) {
            error += 360;
        }

        return error;
    }

    private double getAngleRequired() {
        Pose currentPose = follower.pose();
        // Midline is y = 70.
        // Above midline -> top goal.
        // Below midline -> bottom goal.
        if (currentPose.y() > 70) {
            goal = topGoal;
        } else {
            goal = bottomGoal;
        }

        double diffX = goal.x() - currentPose.x();
        double diffY = goal.y() - currentPose.y();

        return radtoDegrees(Math.atan2(diffY, diffX));
    }

    public void targetToGoal(double goalXOffset) {

        Pose currentPose = follower.pose();

        Pose goal = currentPose.y() > 70
                ? topGoal
                : bottomGoal;

        // Adjust the goal's X coordinate
        double adjustedGoalX = goal.x() + goalXOffset;

        double diffX = adjustedGoalX - currentPose.x();
        double diffY = goal.y() - currentPose.y();

        double requiredAngle = Math.toDegrees(
                Math.atan2(diffY, diffX)
        );

        if (requiredAngle < 0) {
            requiredAngle += 360;
        }

        double error = requiredAngle - radtoDegrees(currentPose.heading());

        while (error > 180) error -= 360;
        while (error < -180) error += 360;

        double servoPosition = errorToServo(error);

        servo1.setPosition(servoPosition);
        servo.setPosition(servoPosition);
    }


    public Command aimCommand() {
        return Command.build()
                .setExecute(this::targetToGoal)
                .requiring(servo);
    }

    public Command defaultCommand() {
        return Command.build()
                .setExecute(() -> {
                    double position = Range.clip(SERVO_CENTER + adjustment, 0, 1);
                    servo.setPosition(position);
                    servo1.setPosition(position);
                })
                .requiring(servo);
    }

    public void adjustIncrease() {
        adjustment += ADJUST_STEP;
    }

    public void adjustDecrease() {
        adjustment -= ADJUST_STEP;
    }

    private double radtoDegrees(double radians) {
        double degrees = Math.toDegrees(radians);
        return ((degrees % 360) + 360) % 360;
    }
}