package org.firstinspires.ftc.teamcode.Opmodes.Prod.Auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Const;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.subsystem.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystem.Turret;

@Autonomous
public class NavaleAuto extends LinearOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56.0173, 5.9076, 180);
    private final Pose path1 = poseFactory.of(9.5749, 5.9061, 180);
    private final Pose point2Start = poseFactory.of(9.5749, 5.9061, 180);
    private final Pose point2 = poseFactory.of(25.9194, 12.5805, 120);
    private final Pose point3Start = poseFactory.of(25.9194, 12.5805, 90);
    private final Pose point3 = poseFactory.of(12.5074, 46.1334, 180);
    private final Pose point3Control1 = poseFactory.of(27.382, 47.6812, 0);
    private final Pose point4 = poseFactory.of(19.9996, 45.9686, 178.7398);
    private final Pose point5 = poseFactory.of(51.2007, 21.5124, 141.9099);
    private final Pose point6 = poseFactory.of(10.1053, 91.5027, 180);
    private final Pose point6Segment2Start = poseFactory.of(10.1053, 91.5027, 120);
    private final Pose point6Segment2End = poseFactory.of(10.1053, 91.5027, 180);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }

    public Path path5() {
        return Paths.line(point4, point5).reverseTangent();
    }

    public Path path6() {
        return Paths.line(point5, point6).heading(Interpolator.piecewise().until(0.9107, Interpolator.tangent).until(1, Interpolator.linear(point6Segment2Start, point6Segment2End)));
    }
    public Command autoPaths(){
        return sequential(
                follow(follower, path1()),
                follow(follower,path2()),
                follow(follower, path3()),
                follow(follower,path4()),
                follow(follower,path5()),
                follow(follower,path6())
        );
    }


    public Follower follower;
    public int pathState = 0;
    public Intake intake;
    public Shooter shooter;
    public Turret turret;
    @Override
    public void runOpMode() throws InterruptedException {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        PoseFactory poseFactory1 =  PoseFactory.degrees();
        ElapsedTime time = new ElapsedTime();
        intake = new Intake(hardwareMap, gamepad1, gamepad2);
        shooter = new Shooter(hardwareMap, follower, true);
        turret = new Turret(follower,hardwareMap, true);
        waitForStart();
        Scheduler.schedule(autoPaths());
        while(opModeIsActive() && !isStopRequested()){
            follower.update();
            Scheduler.execute();
            //autonomousPathUpdate(time);
            //turret.targetToGoal();
        }
    }
//    public void autonomousPathUpdate(ElapsedTime time) {
//
//        switch (pathState) {
//
//            // Start path 1
//            case 0:
//                follower.follow(path1());
//                intake.setPowers(1, 1);
//                pathState = 1;
//                break;
//
//            // Wait for path 1 to finish, then start path 2
//            case 1:
//                if (!follower.isBusy()) {
//                    follower.follow(path2());
//                    time.reset();
//                    pathState = 2;
//                }
//                break;
//
//            // Wait 8 seconds while path 2 runs
//            case 2:
//                if(!follower.isBusy()) {
//                    follower.follow(path3());
//                }
//                if (time.seconds() >= 8) {
//                    shooter.spinToRpm(3000);
//
//                    if (shooter.getRPM() >= 2900) {
//                        intake.intake();
//                        pathState = 3;
//                    }
//                }
//                break;
//
//            case 3:
//                // Next autonomous action
//                break;
//        }
//    }
}
