package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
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

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;
    private DcMotorEx launcher = null; // config l
    private DcMotor intake = null; // config i
    private DcMotor transfer = null; // config - t
    private DcMotor leftFrontDrive = null; // config lf
    private DcMotor leftBackDrive = null; // config - lb
    private DcMotor rightFrontDrive = null; // config rf
    private DcMotor rightBackDrive = null; // config - rb
    private Servo rightRampServo = null; // config - rr
    private Servo leftRampServo = null; // config - lr
    private Servo gateServo = null; // config - gs
    private Limelight3A limelight = null; // config - limelight
    private double SHOOTER_TARGET_VELOCITY = 1250;
    private double SHOOTER_MIN_VELOCITY = 1200;
    private final double REGRESSION_SLOPE = 8.0108;
    private final double REGRESSION_OFFSET = 740;

    private final double CAMERA_HEIGHT_CM = 35.5;
    private final double CAMERA_ANGLE_DEG = 41;
    private final double GOAL_HEIGHT_CM = 126.12161339;
    private double P = 66.0;
    private double I = 0.0;
    private double D = 0.5;
    private double F = 12.5;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.5523, 8.9868, -90);
    private final Pose point1 = poseFactory.of(20.9336, 49.4969, 180);
    private final Pose point1Control1 = poseFactory.of(39.5489, 43.8864, 0);
    private final Pose point2Start = poseFactory.of(20.9336, 49.4969, 180);
    private final Pose point2 = poseFactory.of(12.3183, 48.3709, 180);
    private final Pose point3Start = poseFactory.of(12.3183, 48.3709, 180);
    private final Pose point3 = poseFactory.of(15.7946, 49.1759, 180);
    private final Pose point4Start = poseFactory.of(15.7946, 49.1759, 180);
    private final Pose point4 = poseFactory.of(14.6405, 48.0554, 180);
    private final Pose point5Start = poseFactory.of(14.6405, 48.0554, 180);
    private final Pose point5 = poseFactory.of(20.1259, 49.721, 180);
    private final Pose point6Start = poseFactory.of(20.1259, 49.721, 180);
    private final Pose point6 = poseFactory.of(57.3324, 125.3563, 90);
    private final Pose point6Control1 = poseFactory.of(25.3219, 117.7129, 0);
    private final Pose point7Start = poseFactory.of(57.3324, 125.3563, 90);
    private final Pose point7 = poseFactory.of(46.9805, 122.7537, 90);
    private final Pose point8Start = poseFactory.of(46.9805, 122.7537, 90);
    private final Pose point8 = poseFactory.of(47.2632, 129.2564, 90);
    private final Pose point9Start = poseFactory.of(47.2632, 129.2564, 90);
    private final Pose point9 = poseFactory.of(47.8419, 123.2479, 90);
    private final Pose point10Start = poseFactory.of(47.8419, 123.2479, 90);
    private final Pose point10 = poseFactory.of(47.7458, 128.3556, 90);
    private final Pose point11Start = poseFactory.of(47.7458, 128.3556, 90);
    private final Pose point11 = poseFactory.of(47.8168, 122.1851, 112);
    private final Pose point12Start = poseFactory.of(47.8168, 122.1851, 112);
    private final Pose point12 = poseFactory.of(13.6865, 122.6145, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                /*shootBalls(),
                stopShooter(),
                lowerRamp(),
                intakeOn(),
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                intakeOff(),
                raiseRamp(),
                follow(follower, path4()),
                shootBalls(),
                stopShooter(),
                lowerRamp(),
                follow(follower, path5()),
                intakeOn(),
                follow(follower, path6()),
                follow(follower, path7()),
                raiseRamp(),
                intakeOff(),
                shootBalls(),
                stopShooter(),
                follow(follower, path8()),
                stopAll()
                */

                shootBalls(),
                stopShooter(),
                lowerRamp(),
                intakeOn(),
                follow(follower, path1()),
                follow(follower, path2()),
                waitMs(1000),
                follow(follower, path3()),
                follow(follower, path4()),
                waitMs(500),
                follow(follower, path5()),
                raiseRamp(),
                follow(follower, path6()),
                intakeOff(),
                shootBalls(),
                stopShooter(),
                lowerRamp(),
                intakeOn(),
                follow(follower, path7()),
                follow(follower, path8()),
                waitMs(1000),
                follow(follower, path9()),
                follow(follower, path10()),
                waitMs(500),
                follow(follower, path11()),
                waitMs(200),
                raiseRamp(),
                shootBalls(),
                stopShooter(),
                follow(follower, path12()),
                stopAll()
        );
    }

    private Command shootBalls() {
        return instant(() -> {
            launcher.setVelocity(SHOOTER_TARGET_VELOCITY);
            sleep(1500);
            transfer.setPower(1);
            intake.setPower(1);
            gateServo.setPosition(0.62);
            sleep(1300);
        });
    }

    private Command stopShooter() {
        return instant(() -> {
            launcher.setVelocity(1100);
            gateServo.setPosition(0.4);
            transfer.setPower(0);
            intake.setPower(0);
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
            rightRampServo.setPosition(0.985);
            leftRampServo.setPosition(0.015);
        });
    }

    private Command raiseRamp() {
        return instant(() -> {
            sleep(1000);
            rightRampServo.setPosition(0.5);
            leftRampServo.setPosition(0.5);
        });
    }

    private Command stopAll() {
        return instant(() -> {
            gateServo.setPosition(0.62);
            transfer.setPower(0);
            intake.setPower(0);
            launcher.setVelocity(0);
            leftRampServo.setPosition(0.985);
            rightRampServo.setPosition(0.015);
        });
    }

    @Override
    public void runOpMode() {

        launcher = hardwareMap.get(DcMotorEx.class, "l");
        intake = hardwareMap.get(DcMotor.class, "i");
        transfer = hardwareMap.get(DcMotor.class, "t");
        leftFrontDrive = hardwareMap.get(DcMotor.class, "lf");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rf");
        leftBackDrive = hardwareMap.get(DcMotor.class, "lb");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rb");
        rightRampServo = hardwareMap.get(Servo.class, "rr");
        leftRampServo = hardwareMap.get(Servo.class, "lr");
        gateServo = hardwareMap.get(Servo.class, "gs");

        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P,I,D,F));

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

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, point1Control1, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10);
    }

    public Path path11() {
        return Paths.line(point11Start, point11).linear(point11Start, point11);
    }

    public Path path12() {
        return Paths.line(point12Start, point12).linear(point12Start, point12);
    }
}
