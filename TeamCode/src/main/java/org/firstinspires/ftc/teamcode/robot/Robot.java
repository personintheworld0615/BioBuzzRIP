
package org.firstinspires.ftc.teamcode.robot;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.loop;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Util.MyTelem;
import org.firstinspires.ftc.teamcode.Util.PoseStorage;
import org.firstinspires.ftc.teamcode.robot.subsystem.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.subsystem.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystem.Turret;

@Config
public class Robot {

    // Subsystems
    public Shooter shooter;
    public Intake intake;
    public Turret turret;
    public Drivetrain drivetrain;
    public Follower follower;

    // Blocker
    private Servo blocker;
    public static double blockerShoot = 0.15;

    // Gamepads
    private Gamepad driver;
    private Gamepad operator;

    // Commands
    private Command intakeCommand;
    private Command intakemore;

    private Command turretCommand;
    private Command drive;

    private Command prepshootingtime;
    private Command shoot;
    private Command shooterStuff;
    // Add near blockerShoot at the top of Robot.java:
    public static int SPINUP_TIMEOUT_MS = 2500;


    private boolean turretOff = false;
    private Pose posereset;

    // Constructor
    public Robot(HardwareMap hardwareMap, Follower follower,
                 Gamepad gamepad1, Gamepad gamepad2, boolean red) {

        driver = gamepad1;
        operator = gamepad2;
        this.follower = follower;

        // Initialize blocker
        blocker = hardwareMap.get(Servo.class, "blocker");

        if (PoseStorage.mypose != null) {
            this.follower.setPose(PoseStorage.mypose);
        } else {
            this.follower.setPose(new Pose(72, 72, 0));
        }

        if (red) {
            posereset = new Pose(6.06, 112.42, 0);
        } else {
            posereset = new Pose(135.64, 29.2, Math.toRadians(180));
        }

        shooter = new Shooter(hardwareMap, follower, red);
        intake = new Intake(hardwareMap, driver, operator);
        turret = new Turret(follower, hardwareMap);
        drivetrain = new Drivetrain(hardwareMap, this.follower);

        initializeCommands();
    }

    // Initialize all commands once
    private void initializeCommands() {

        intakeCommand = parallel(
                intake.intake(),
                instant(()->blocker.setPosition(0.6))
        );

        intakemore = intake.intakemore();

        turretCommand = loop(sequential(
                turret.defaultCommand().until(() -> operator.leftBumperWasPressed()),
                turret.aimCommand().until(() -> operator.leftBumperWasPressed())
        ));
        turretCommand = loop(turretCommand);

        // Drivetrain
        drive = loop(infinite(
                () -> drivetrain.combinedDrive(driver)
        ));

        prepshootingtime = Command.build()
                .setStart(() -> {
                    blocker.setPosition(blockerShoot);
                })
                .setExecute(() -> {
                    intake.setPowers(0, 0);
                    shooter.spinToRpm(false);
                })
                .setPriority(50)
                .requiring(intake, shooter);

        shoot = Command.build()
                .setExecute(() -> {
                    intake.setPowers(1.0, 1.0);
                    shooter.spinToRpm(true);
                })
                .setDone(
                        () -> operator.left_trigger <= 0.5
                )
                .setEnd(endCondition -> {
                    intake.setPowers(0, 0);
                    shooter.stop();
                })
                .setPriority(50)
                .requiring(intake, shooter);

        shooterStuff = deadline(
                sequential(
                        race(
                                prepshootingtime.until(() ->
                                        shooter.isRPMGood() ||
                                                operator.left_trigger <= 0.5
                                ),
                                waitMs(SPINUP_TIMEOUT_MS) // Safety timeout: never freeze if RPM hovers just outside the window
                        ),

                        conditional(
                                () -> operator.left_trigger > 0.5,

                                shoot.until(() ->
                                        operator.left_trigger <= 0.5
                                ),

                                instant(() -> {
                                    intake.stop();
                                    shooter.stop();
                                })
                        )
                )
        );

//                turret.aimCommand()
//                        .until(() -> operator.left_trigger <= 0.5)
//                        .unless(() -> turretOff)

    }

    // Handle gamepad inputs
    public void MainLoop() {
        if(!Scheduler.isScheduled(turretCommand)){
            Scheduler.schedule(turretCommand);
        }

        // Drivetrain
        if (!Scheduler.isScheduled(drive)) {
            Scheduler.schedule(drive);
        }

        if (operator.right_trigger > 0.5 &&
                !Scheduler.isScheduled(intakeCommand)) {
            Scheduler.schedule(intakeCommand);
        }

        if (operator.rightBumperWasPressed()) {
            Scheduler.schedule(intakemore);
        }

//        if (operator.dpadLeftWasPressed()) {
//            turretOff = !turretOff;
//            Scheduler.schedule(turret.defaultCommand());
//        }

        if (operator.dpadDownWasPressed()) {
            shooter.offdecrease();
        }
        if (operator.dpadLeftWasPressed()) {
            shooter.offreset();
        }

        if (driver.dpadUpWasPressed()) {
            follower.setPose(posereset);
        }

        if (operator.dpadUpWasPressed()) {
            shooter.offincrease();
        }

        if (operator.left_trigger > 0.5 &&
                !shooterStuff.isScheduled()) {
            shooterStuff.schedule();
        }
    }

    public Command autonShootSequence(boolean stopFlywheelAfter) {

        Command prep = Command.build()
                .setExecute(() -> {
                    blocker.setPosition(0.15);
                    intake.setPowers(0, 0);
                    shooter.spinToRpm(3200);
                })
                .requiring(intake, shooter);

        Command shoot = Command.build()
                .setExecute(() -> {
                    intake.setPowers(1.0, 1.0);
                    shooter.spinToRpm(3200);
                })
                .setEnd(endCondition -> {
                    intake.setPowers(0, 0);
                    if (stopFlywheelAfter) shooter.stop();
                })
                .requiring(intake, shooter);

        return sequential(
                race(
                        prep.until(() -> shooter.isRPMGood(3100, 3300)),
                        waitMs(1500)
                ),
                race(
                        shoot,
                        waitMs(3000)
                )
        );
    }

    public void update() {
        follower.update();
        MainLoop();
        Scheduler.execute();
        MyTelem.update();
    }

    public void autoUpdate() {
        follower.update();
        Scheduler.execute();
    }
}
