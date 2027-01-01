
package org.firstinspires.ftc.teamcode.robot;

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
import org.firstinspires.ftc.teamcode.pedro.PinpointGuard;
import org.firstinspires.ftc.teamcode.robot.subsystem.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.subsystem.Flower;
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
    public Flower flower;
    public Follower follower;
    public PinpointGuard pinpointGuard;

    // Blocker
    private Servo blocker;
    public static double blockerShoot = 0.63;

    // Gamepads
    private Gamepad driver;
    private Gamepad operator;

    // Intake commands
    private Command normalIntakeCommand;
    private Command legIntakeCommand;
    private Command extendedIntakeCommand;
    private Command reverseIntakeCommand;

    // Other commands
    private Command turretCommand;
    private Command drive;
    private Command flowerCommand;

    private Command prepshootingtime;
    private Command shoot;
    private Command shooterStuff;

    // false = Normal mode (X)
    // true = Leg intake mode (B)
    private boolean legIntakeMode = false;

    // Safety timeout
    public static int SPINUP_TIMEOUT_MS = 1500;

    private Pose posereset;

    public Robot(
            HardwareMap hardwareMap,
            Follower follower,
            Gamepad gamepad1,
            Gamepad gamepad2,
            boolean red
    ) {

        driver = gamepad1;
        operator = gamepad2;
        this.follower = follower;

        blocker = hardwareMap.get(Servo.class, "blocker");

        if (PoseStorage.mypose != null) {
            this.follower.setPose(PoseStorage.mypose);
        } else {
            this.follower.setPose(new Pose(72, 72, 0));
        }

        if (red) {
            posereset = new Pose(6.06, 112.42, 0);
        } else {
            posereset = new Pose(
                    135.64,
                    29.2,
                    Math.toRadians(180)
            );
        }

        shooter = new Shooter(hardwareMap, follower, red);
        intake = new Intake(hardwareMap, driver, operator);
        turret = new Turret(follower, hardwareMap);
        drivetrain = new Drivetrain(hardwareMap, this.follower);
        flower = new Flower(hardwareMap);
        pinpointGuard = new PinpointGuard(hardwareMap, this.follower);

        initializeCommands();
    }

    private void initializeCommands() {

        // =========================
        // INTAKE
        // =========================

        normalIntakeCommand = parallel(
                intake.intake(),
                instant(() -> blocker.setPosition(0.43))
                // blocker close position hopefully
        );

        legIntakeCommand = parallel(
                intake.intakeleg(),
                instant(() -> blocker.setPosition(0.43))
        );

        extendedIntakeCommand = intake.intakemore();

        reverseIntakeCommand = intake.reverse().until(()->operator.rightBumperWasReleased());

        // =========================
        // FLOWER
        // =========================

        flowerCommand = loop(
                sequential(
                        flower.up().until(() -> operator.aWasPressed()),
                        flower.down().until(() -> operator.aWasPressed())
                )
        );

        // =========================
        // TURRET
        // =========================

        turretCommand = loop(
                sequential(
                        turret.defaultCommand().until(
                                () -> operator.leftBumperWasPressed()
                        ),

                        turret.aimCommand().until(
                                () -> operator.leftBumperWasPressed()
                        )
                )
        );

        // =========================
        // DRIVETRAIN
        // =========================

        drive = loop(
                infinite(() ->
                        drivetrain.combinedDrive(driver)
                )
        );

        // =========================
        // SHOOTER PREPARATION
        // =========================

        prepshootingtime = Command.build()
                .setStart(() -> {
                    blocker.setPosition(blockerShoot);
                })
                .setExecute(() -> {
                    intake.setPowers(0, 0);
                    shooter.spinToRpm();
                })
                .setPriority(50)
                .requiring(intake, shooter);

        // =========================
        // SHOOTING
        // =========================

        shoot = Command.build()
                .setExecute(() -> {
                    intake.setPowers(1.0, 1.0);
                    shooter.spinToRpm();
                })
                .setDone(() ->
                        operator.left_trigger <= 0.5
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
                                        shooter.isRPMGood()
                                                || operator.left_trigger <= 0.5
                                ),

                                waitMs(SPINUP_TIMEOUT_MS)
                        ),

                        conditional(
                                () -> operator.left_trigger > 0.5
                                        && shooter.isRPMGood(),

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
    }

    // =========================
    // INTAKE SCHEDULING
    // =========================

    private boolean isIntakeScheduled() {
        return Scheduler.isScheduled(normalIntakeCommand)
                || Scheduler.isScheduled(legIntakeCommand)
                || Scheduler.isScheduled(extendedIntakeCommand)
                || Scheduler.isScheduled(reverseIntakeCommand);
    }

    private void handleIntake() {

//        // B = Leg intake mode
//        if (operator.bWasPressed()) {
//            legIntakeMode = true;
//        }

        // X = Normal intake mode
        if (operator.xWasPressed()) {
            legIntakeMode = false;
        }

        // Right trigger = Mode-dependent intake
        if (operator.right_trigger > 0.5
                && !operator.right_bumper
                && !isIntakeScheduled()) {

            if (legIntakeMode) {
                Scheduler.schedule(legIntakeCommand);
            } else {
                Scheduler.schedule(normalIntakeCommand);
            }
        }

        // Right bumper = Mode-dependent secondary intake
        if (operator.rightBumperWasPressed()) {

            if (legIntakeMode) {
                Scheduler.schedule(extendedIntakeCommand);
            } else {
                Scheduler.schedule(reverseIntakeCommand);
            }
        }
    }

    // =========================
    // MAIN TELEOP LOOP
    // =========================

    public void MainLoop() {

        if (!Scheduler.isScheduled(flowerCommand)) {
            Scheduler.schedule(flowerCommand);
        }

        if (!Scheduler.isScheduled(turretCommand)) {
            Scheduler.schedule(turretCommand);
        }

        if (!Scheduler.isScheduled(drive)) {
            Scheduler.schedule(drive);
        }

        handleIntake();

        // Shooter offset adjustment
        if (operator.dpadDownWasPressed()) {
            shooter.offdecrease();
        }

        if (operator.dpadLeftWasPressed()) {
            shooter.offreset();
        }

        if (operator.dpadUpWasPressed()) {
            shooter.offincrease();
        }

        // Turret adjustment
        if (operator.xWasPressed()) {
            turret.adjustDecrease();
        }

        if (operator.bWasPressed()) {
            turret.adjustIncrease();
        }

        // Reset drivetrain pose
        if (driver.dpadUpWasPressed()) {
            follower.setPose(posereset);
        }

        // Shooting
        if (operator.left_trigger > 0.5
                && !shooterStuff.isScheduled()) {
            shooterStuff.schedule();
        }
    }

    // =========================
    // AUTONOMOUS SHOOTING
    // =========================

    public Command autonShootSequence(boolean stopFlywheelAfter) {

        Command prep = Command.build()
                .setExecute(() -> {
                    blocker.setPosition(0.12);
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

                    if (stopFlywheelAfter) {
                        shooter.stop();
                    }
                })
                .requiring(intake, shooter);

        // Wait for stable RPM, or timeout.
        Command waitForReady = race(
                prep.until(() ->
                        shooter.isRPMGood(3100, 3300)
                ),

                waitMs(1500)
        );

        // Shoot only if stable RPM was achieved.
        Command shootIfReady = conditional(
                () -> shooter.isRPMGood(3100, 3300),

                race(
                        shoot,
                        waitMs(3000)
                ),

                instant(() -> {
                    intake.setPowers(0, 0);

                    if (stopFlywheelAfter) {
                        shooter.stop();
                    }
                })
        );

        return sequential(
                waitForReady,
                shootIfReady
        );
    }

    // =========================
    // TELEOP UPDATE
    // =========================

    public void update() {

        follower.update();
        pinpointGuard.update();

        MainLoop();

        Scheduler.execute();

        MyTelem.update();
    }

    // =========================
    // AUTONOMOUS UPDATE
    // =========================

    public void autoUpdate() {

        follower.update();
        pinpointGuard.update();

        Scheduler.execute();
    }
}
