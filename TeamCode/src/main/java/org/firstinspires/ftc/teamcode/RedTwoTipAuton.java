package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.hardware.limelightvision.LLResult;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Red Two Tip Auton", group = "Autonomous")
public class RedTwoTipAuton extends LinearOpMode {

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
    private double SHOOTER_TARGET_VELOCITY = 1240;
    private double SHOOTER_MIN_VELOCITY = 1200;
    private final double REGRESSION_SLOPE = 5.58115;
    private final double REGRESSION_OFFSET = 561.82984;

    private final double CAMERA_HEIGHT_CM = 39.37;
    private final double CAMERA_ANGLE_DEG = 41;
    private final double GOAL_HEIGHT_CM = 129.54;
    private double P = 80.0;
    private double I = 0.0;
    private double D = 0.5;
    private double F = 12.5;
    private VoltageSensor voltageSensor = null;
    private final double NOMINAL_VOLTAGE = 12.8;
    private int currentPipeline = -1;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.5523, 8.9868, -90);
    private final Pose point1 = poseFactory.of(23.1517, 48.3058, 180);
    private final Pose point1Control1 = poseFactory.of(39.5489, 43.8864, 0);
    private final Pose point2Start = poseFactory.of(23.1517, 48.3058, 180);
    private final Pose point2 = poseFactory.of(15.4346, 48.0716, 180);
    private final Pose point3Start = poseFactory.of(15.4346, 48.0716, 180);
    private final Pose point3 = poseFactory.of(15.1067, 48.2242, 180);
    private final Pose point4Start = poseFactory.of(15.1067, 48.2242, 180);
    private final Pose point4 = poseFactory.of(14.5945, 48.2366, 180);
    private final Pose point5Start = poseFactory.of(14.5945, 48.2366, 180);
    private final Pose point5 = poseFactory.of(23.2173, 48.1604, 180);
    private final Pose point6Start = poseFactory.of(23.2173, 48.1604, 180);
    private final Pose point6 = poseFactory.of(57.1843, 125.9483, 90);
    private final Pose point6Control1 = poseFactory.of(25.3219, 117.7129, 0);
    private final Pose point7Start = poseFactory.of(57.1843, 125.9483, 90);
    private final Pose point7 = poseFactory.of(48.7677, 124.1498, 90);
    private final Pose point8Start = poseFactory.of(48.7677, 124.1498, 90);
    private final Pose point8 = poseFactory.of(48.9253, 128.6116, 90);
    private final Pose point9Start = poseFactory.of(48.9253, 128.6116, 90);
    private final Pose point9 = poseFactory.of(49.1087, 123.7181, 90);
    private final Pose point10Start = poseFactory.of(49.1087, 123.7181, 90);
    private final Pose point10 = poseFactory.of(49.1963, 129.0686, 90);
    private final Pose point11Start = poseFactory.of(49.1963, 129.0686, 90);
    private final Pose point11 = poseFactory.of(49.2453, 123.6368, 112);
    private final Pose point12Start = poseFactory.of(49.2453, 123.6368, 112);
    private final Pose point12 = poseFactory.of(20.199, 124.1933, 0);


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

                firstShots(),
                stopShooter(),
                lowerRamp(),
                intakeOn(),
                follow(follower, path1()),
                follow(follower, path2()),
                waitMs(1000),
                follow(follower, path3()),
                follow(follower, path4()),
                waitMs(400),
                follow(follower, path5()),
                raiseRamp(),
                follow(follower, path6()),
                instant(() -> follower.stop()),
                intakeOff(),
                shootBalls(1150),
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
                instant(() -> follower.stop()),
                shootBalls(1150),
                stopShooter(),
                follow(follower, path12()),
                instant(() -> follower.stop())
                //stopShooter()
        );
    }

    /*private Command shootBalls() {
        return instant(() -> {
            updateLauncherPIDF();
            launcher.setVelocity(getTargetVelocity());
            sleep(1000);
            intake.setPower(0.5);
            transfer.setPower(1);
            gateServo.setPosition(0.2);// can I make it so that when it is intaking, the transfer isn't on and when it's shooting the transfer is on and the intake isn't
            sleep(1300);
        });
    }
    */

    public Command shootBalls(double velocity) {
        return instant(() -> {
            updateLauncherPIDF();
            launcher.setVelocity(velocity);

            // Wait until the flywheel is within 30 ticks/s of the target (give up after 1.5 s)
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && timer.milliseconds() < 1500
                    && Math.abs(launcher.getVelocity() - velocity) > 30) {
                telemetry.addData("shooter target", velocity);
                telemetry.addData("shooter actual", launcher.getVelocity());
                telemetry.update();
            }

            intake.setPower(0.5);
            transfer.setPower(1);
            gateServo.setPosition(0.2);
            sleep(1300);
        });
    }

    public Command firstShots() {
        return instant(() -> {
            updateLauncherPIDF();
            launcher.setVelocity(getTargetVelocity());
            sleep(2200);
            intake.setPower(0.5);
            transfer.setPower(1);
            gateServo.setPosition(0.2);// can I make it so that when it is intaking, the transfer isn't on and when it's shooting the transfer is on and the intake isn't
            sleep(1300);
        });
    }

    public Command stopShooter() {
        return instant(() -> {
            launcher.setVelocity(1100);
            gateServo.setPosition(0.35);
            transfer.setPower(0);
            intake.setPower(0);
        });
    }

    public Command intakeOn() {
        return instant(() -> {
            intake.setPower(1);
            transfer.setPower(0.174);
        });
    }

    public Command intakeOff() {
        return instant(() -> {
            intake.setPower(0);
            transfer.setPower(0);
        });
    }

    public Command lowerRamp() {
        return instant(() -> {
            rightRampServo.setPosition(1);
            leftRampServo.setPosition(0);
        });
    }

    public Command raiseRamp() {
        return instant(() -> {
            sleep(1000);
            rightRampServo.setPosition(0.55);
            leftRampServo.setPosition(0.45);
        });
    }

    public Command stopAll() {
        return instant(() -> {
            gateServo.setPosition(0.2);
            transfer.setPower(0);
            intake.setPower(0);
            launcher.setVelocity(0);
            leftRampServo.setPosition(1);
            rightRampServo.setPosition(0);
        });
    }

    private void updateLauncherPIDF() {
        double voltage = voltageSensor.getVoltage();
        double compensatedF = F * (NOMINAL_VOLTAGE / voltage);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, compensatedF));
    }

    private double getDistanceCm() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getPipelineIndex() != currentPipeline) {
            return -1;
        }
        double angleDeg = CAMERA_ANGLE_DEG + result.getTy();
        return (GOAL_HEIGHT_CM - CAMERA_HEIGHT_CM) / Math.tan(Math.toRadians(angleDeg));
    }

    private double getTargetVelocity() {
        double distance = getDistanceCm();
        if (distance <= 0) {
            return SHOOTER_TARGET_VELOCITY;
        }
        return REGRESSION_SLOPE * distance + REGRESSION_OFFSET;
    }

    private void updatePipeline() {
        int wantedPipeline;
        if (follower.pose().y() > 70.75) {
            wantedPipeline = 5;
        } else {
            wantedPipeline = 4;
        }

        if (wantedPipeline != currentPipeline) {
            limelight.pipelineSwitch(wantedPipeline);
            currentPipeline = wantedPipeline;
        }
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
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        updateLauncherPIDF();

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();
        updatePipeline();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            updatePipeline();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("distance cm", getDistanceCm());
            telemetry.addData("target velocity", getTargetVelocity());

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
