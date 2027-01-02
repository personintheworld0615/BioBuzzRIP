package org.firstinspires.ftc.teamcode.Opmodes.Prod.Auto.Red;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Util.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;

import java.util.function.BooleanSupplier;

@Autonomous(name = "Flower Auto Red Good")
@Config
public class FlowerAutoRedGood extends LinearOpMode {

    public static Follower follower;
    public static Robot robot;
    public static Servo blocker;

    // Path completion (0-1) at which actions trigger
    public static double PATH1_INTAKE_START = 0.7;
    public static double FLOWER_DOWN_START = 0.8;
    public static double SHOOT_PREP_START = 0.8;

    // Timing
    public static double GARDEN_INTAKE_WAIT_MS = 1000;
    public static double INTAKE_CARRYOVER_MS = 750;
    public static double SPINUP_TIMEOUT_MS = 1500;
    public static double STREAM_SHOOT_MS = 5000;
    public static double FINAL_SHOOT_MS = 3000;
    public static double PATH_TIMEOUT_MS = 10000;

    // Same closed value Robot uses for intaking; open value is Robot.blockerShoot.
    public static double BLOCKER_CLOSED = 0.43;

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    public static final Pose start =poseFactory.of(59.7232, 4.8159, 90);
    private static final Pose path1 = poseFactory.of(8.7418, 8.2773, 180);
    private static final Pose path1Control1 = poseFactory.of(62.0014, 21.6842, 0);
    private static final Pose path1Control2 = poseFactory.of(19.3684, 4.982, 0);
    private static final Pose path1Segment1Start = poseFactory.of(8.7418, 8.2773, 90);
    private static final Pose path1Segment1End = poseFactory.of(8.7418, 8.2773, 180);
    private static final Pose path1Segment2Heading = poseFactory.of(8.7418, 8.2773, 180);
    private static final Pose path2 = poseFactory.of(46.3306, 128.4145, 90);
    private static final Pose path2Control1 = poseFactory.of(27.2305, 53.1331, 0);
    private static final Pose path2Control2 = poseFactory.of(21.9416, 101.1883, 0);
    private static final Pose path2Control3 = poseFactory.of(47.0188, 105.3931, 0);
    private static final Pose path2Segment1Start = poseFactory.of(46.3306, 128.4145, 180);
    private static final Pose path2Segment1End = poseFactory.of(46.3306, 128.4145, 90);
    private static final Pose path2Segment2Heading = poseFactory.of(46.3306, 128.4145, 90);
    private static final Pose path3 = poseFactory.of(13.1381, 46.3495, 180);
    private static final Pose path3Control1 = poseFactory.of(22.7399, 101.2465, 0);
    private static final Pose path3Control2 = poseFactory.of(44.0801, 39.2626, 0);
    private static final Pose path3Segment1Start = poseFactory.of(13.1381, 46.3495, 90);
    private static final Pose path3Segment1End = poseFactory.of(13.1381, 46.3495, 180);
    private static final Pose path4 = poseFactory.of(29.6094, 20.2632, 90);
    private static final Pose path4Control1 = poseFactory.of(25.5166, 44.6416, 0);
    private static final Pose path4Control2 = poseFactory.of(27.7133, 39.5587, 0);
    private static final Pose path4Segment1Start = poseFactory.of(29.6094, 20.2632, 180);
    private static final Pose path4Segment1End = poseFactory.of(29.6094, 20.2632, 90);
    private static final Pose point5 = poseFactory.of(13.4198, 92.5572, 102.6226);

    // =========================
    // PATHS
    // =========================

    public static Path path1() {
        return Paths.curve(start, path1Control1, path1Control2, path1)
                .heading(Interpolator.piecewise()
                        .until(0.5, Interpolator.linear(path1Segment1Start, path1Segment1End))
                        .until(1, Interpolator.constant(path1Segment2Heading)));
    }

    public static Path path2() {
        return Paths.curve(path1, path2Control1, path2Control2, path2Control3, path2)
                .heading(Interpolator.piecewise()
                        .until(0.8, Interpolator.linear(path2Segment1Start, path2Segment1End))
                        .until(1, Interpolator.constant(path2Segment2Heading)));
    }

    public static Path path3() {
        return Paths.curve(path2, path3Control1, path3Control2, path3)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.linear(path3Segment1Start, path3Segment1End)));
    }

    public static Path path4() {
        return Paths.curve(path3, path4Control1, path4Control2, path4)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.linear(path4Segment1Start, path4Segment1End)));
    }

    public static Path path5() {
        return Paths.line(path4, point5).tangent();
    }

    // =========================
    // HELPERS
    // =========================

    private static BooleanSupplier reached(double completion) {
        return () -> follower.completion() >= completion;
    }

    private static void startIntake() {
        blocker.setPosition(BLOCKER_CLOSED);
        robot.intake.setPowers(1.0, 1.0);
    }

    // Path ends when it finishes normally or after PATH_TIMEOUT_MS.
    public static Command followWithTimeout(Path path) {
        return race(
                waitMs(PATH_TIMEOUT_MS),
                follow(follower, path)
        );
    }

    // Start-of-path rule: shooter stops immediately,
    // intake + transfer keep running briefly, then stop.
    public static Command pathStart() {
        return sequential(
                instant(() -> {
                    robot.shooter.stop();
                    blocker.setPosition(BLOCKER_CLOSED);
                }),
                waitMs(INTAKE_CARRYOVER_MS),
                instant(() -> robot.intake.stop())
        );
    }

    public static Command spinShooter() {
        return infinite(() -> robot.shooter.spinToRpm());
    }

    // Spin up (or timeout), then open the blocker and feed everything
    // continuously while aiming, so balls stream through the shooter.
    public static Command shootAll(double feedMs) {
        return deadline(
                sequential(
                        race(
                                waitUntil(() -> robot.shooter.isRPMGood()),
                                waitMs(SPINUP_TIMEOUT_MS)
                        ),
                        instant(() -> {
                            blocker.setPosition(Robot.blockerShoot);
                            robot.intake.setPowers(1.0, 1.0);
                        }),
                        waitMs(feedMs)
                ),
                spinShooter(),
                robot.turret.aimCommand()
        );
    }

    // =========================
    // STEPS
    // =========================

    // Drive to garden, intake from 70%, keep intaking 1s after arriving.
    public static Command gardenStep() {
        return sequential(
                deadline(
                        followWithTimeout(path1()),
                        robot.flower.up(),
                        robot.turret.defaultCommand(),
                        sequential(
                                waitUntil(reached(PATH1_INTAKE_START)),
                                instant(FlowerAutoRedGood::startIntake)
                        )
                ),
                instant(FlowerAutoRedGood::startIntake),
                waitMs(GARDEN_INTAKE_WAIT_MS)
        );
    }

    // Drive to flower. At 80%: flower down, intake, spin up, aim.
    // Then stream all 8 balls (4 garden + 4 flower) in one go.
    public static Command flowerStep() {
        return sequential(
                deadline(
                        followWithTimeout(path2()),
                        pathStart(),
                        sequential(
                                robot.flower.up().until(reached(FLOWER_DOWN_START)),
                                robot.flower.down()
                        ),
                        sequential(
                                waitUntil(reached(FLOWER_DOWN_START)),
                                instant(FlowerAutoRedGood::startIntake),
                                spinShooter()
                        ),
                        sequential(
                                robot.turret.defaultCommand().until(reached(FLOWER_DOWN_START)),
                                robot.turret.aimCommand()
                        )
                ),
                shootAll(STREAM_SHOOT_MS)
        );
    }

    // Drive to third pickup. At 80%: flower down, intake.
    public static Command thirdPickupStep() {
        return deadline(
                followWithTimeout(path3()),
                pathStart(),
                robot.turret.defaultCommand(),
                sequential(
                        robot.flower.up().until(reached(FLOWER_DOWN_START)),
                        robot.flower.down()
                ),
                sequential(
                        waitUntil(reached(FLOWER_DOWN_START)),
                        instant(FlowerAutoRedGood::startIntake)
                )
        );
    }

    // Drive to final shot, spin up and aim near the end, then shoot everything.
    public static Command finalShootStep() {
        return sequential(
                deadline(
                        followWithTimeout(path4()),
                        pathStart(),
                        robot.flower.up(),
                        sequential(
                                waitUntil(reached(SHOOT_PREP_START)),
                                spinShooter()
                        ),
                        sequential(
                                robot.turret.defaultCommand().until(reached(SHOOT_PREP_START)),
                                robot.turret.aimCommand()
                        )
                ),
                shootAll(FINAL_SHOOT_MS)
        );
    }

    public static Command parkStep() {
        return deadline(
                followWithTimeout(path5()),
                pathStart(),
                robot.flower.up(),
                robot.turret.defaultCommand()
        );
    }

    public static Command autoRoutine() {
        return sequential(
                gardenStep(),
                flowerStep(),
                thirdPickupStep(),
                finalShootStep(),
                parkStep()
        );
    }

    @Override
    public void runOpMode() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap, follower, gamepad1, gamepad2, true);

        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setPosition(BLOCKER_CLOSED);

        follower.setPose(start);
        follower.update();

        waitForStart();

        if (isStopRequested()) return;

        Scheduler.schedule(autoRoutine());

        while (opModeIsActive() && !isStopRequested()) {

            PoseStorage.mypose = follower.pose();

            follower.update();
            // robot.pinpointGuard.update();
            Scheduler.execute();
        }
    }
}
