/*package org.firstinspires.ftc.teamcode.not_using_autons;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

//@Autonomous(name = "Red Hand Coded Auton", group = "Autonomous")

public class HandCodedRedAuton extends LinearOpMode{
    private Follower follower;
    private DcMotorEx launcher = null; // config l
    private DcMotor intake = null; // config i
    private DcMotor transfer = null; // config - t
    private Servo rightRampServo = null; // config - rr
    private Servo leftRampServo = null; // config - lr
    private Servo gateServo = null; // config - gs
    private double SHOOTER_TARGET_VELOCITY = 1250;
    private double SHOOTER_MIN_VELOCITY = 1200;



    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.7629, 7.0133, -90);
    private final Pose path1 = poseFactory.of(59.1576, 15.2782, -90);
    private final Pose point2Start = poseFactory.of(59.1576, 15.2782, -90);
    private final Pose point2 = poseFactory.of(10.6934, 15.8776, -90);
    private final Pose point3Start = poseFactory.of(10.6934, 15.8776, -90);
    private final Pose point3 = poseFactory.of(8.7292, 8.2992, -90);
    private final Pose point4Start = poseFactory.of(8.7292, 8.2992, -90);
    private final Pose point4 = poseFactory.of(58.9151, 122.958, 90);
    private final Pose point4Control1 = poseFactory.of(27.0896, 109.7951, 0);
    private final Pose point5Start = poseFactory.of(58.9151, 122.958, 90);
    private final Pose point5 = poseFactory.of(13.0554, 117.0758, 0);


    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                //-------Path 1-------
                follow(follower, path1()),
                shootBalls(),

                //-------Path 2-------
                stopShooter(),
                follow(follower, path2()),

                //-------Path 3-------
                intakeOn(),
                follow(follower, path3()),
                intakeOff(),

                //-------Path 4-------
                follow(follower, path4()),
                shootBalls(),

                //-------Path 5-------
                stopShooter(),
                follow(follower, path5()),
                stopAll()
        );
    }

    private Command shootBalls() {
        return instant(() -> {
           launcher.setVelocity(SHOOTER_TARGET_VELOCITY);
           sleep(1000);
            transfer.setPower(1);
           gateServo.setPosition(0.94);
        });
    }

    private Command stopShooter() {
        return instant(() -> {
            launcher.setVelocity(0);
            gateServo.setPosition(0.66);
            transfer.setPower(0);
        });
    }

    private Command intakeOn() {
        return instant(() -> {
            intake.setPower(1);
            transfer.setPower(1);
        });
    }

    private Command intakeOff() {
        return instant(() -> {
            intake.setPower(0);
            transfer.setPower(0);
        });
    }

    private Command lowerRamp() {
        return instant(() -> {
            rightRampServo.setPosition(0.45);
            leftRampServo.setPosition(0.55);
        });
    }

    private Command raiseRamp() {
        return instant(() -> {
            rightRampServo.setPosition(0.9);
            leftRampServo.setPosition(0.1);
        });
    }

    private Command stopAll() {
        return instant(() -> {
           gateServo.setPosition(0.66);
           transfer.setPower(0);
           intake.setPower(0);
           launcher.setVelocity(0);
           leftRampServo.setPosition(0.55);
           rightRampServo.setPosition(0.45);
        });
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Launcher Velocity", "%5f", launcher.getVelocity());
            telemetry.addData("Launcher RPM", "%5f", launcher.getVelocity() * 60 / 28);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }
}

 */
