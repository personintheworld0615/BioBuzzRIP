
package org.firstinspires.ftc.teamcode.robot.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class Flower {

    private Servo flower1;
    private Servo flower2;

    public static double LOWER_POSITION = 0.7;
    public static double RAISE_POSITION = 0.6;

    public Flower(HardwareMap hardwareMap) {
        flower1 = hardwareMap.get(Servo.class, "flower1");
        flower2 = hardwareMap.get(Servo.class, "flower2");

        flower1.setDirection(Servo.Direction.REVERSE);
    }

    public Command down() {
        return Command.build()
                .setStart(() -> {
                    flower1.setPosition(LOWER_POSITION);
                    flower2.setPosition(LOWER_POSITION);
                })
                .requiring(this);
    }

    public Command up() {
        return Command.build()
                .setStart(() -> {
                    flower1.setPosition(RAISE_POSITION);
                    flower2.setPosition(RAISE_POSITION);
                })
                .requiring(this);
    }
}
