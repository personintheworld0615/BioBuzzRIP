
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
    public static double SERVO_RANGE_DEG = 350;
    public static boolean SERVO_REVERSED = false;
    public static double AIM_TOLERANCE_DEG = 0.01;

    InterpLUT lut;
    // YO YOU GOTTA PASS IN HARDWAREMAP
    public Turret(Follower follower, HardwareMap hw, boolean red) {
        this.follower = follower;
        servo = hw.get(Servo.class, "turret1");
        servo1 = hw.get(Servo.class, "turret2");

        if (red) {
            topGoal = new Pose(58, 86);
            bottomGoal = new Pose(58, 55);
        } else {
            topGoal = new Pose(90, 86);
            bottomGoal = new Pose(78, 55);
        }
        lut = new InterpLUT();
        // add interpoelated lookup table its gonna make ti easier

    }

    public void targetToGoal() {
        double error = getError();
        double ticks = errorToServo(error);
        servo.setPosition(ticks);
        servo1.setPosition(ticks);

    }

    private double errorToServo(double error) {
        // this part is the only thing im not confident on
        double direction = SERVO_REVERSED ? -1 : 1;
        double ticks = Range.clip(
                SERVO_CENTER + direction * error / SERVO_RANGE_DEG,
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
                + "Turret error: " + error;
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
    public boolean isAimed() {
        double error = getError();
        double ticks = errorToServo(error);
        return Math.abs(ticks-servo.getPosition()) <= AIM_TOLERANCE_DEG;
    }



    public Command aimCommand() {
        return Command.build()
                .setExecute(this::targetToGoal)
                .requiring(servo);
    }

    public Command defaultCommand() {
        return Command.build()
                .setExecute(() -> {
                    servo.setPosition(SERVO_CENTER);
                    servo1.setPosition(SERVO_CENTER);
                })
                .requiring(servo);
    }

    private double radtoDegrees(double radians) {
        double degrees = Math.toDegrees(radians);
        return ((degrees % 360) + 360) % 360;
    }
}