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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;

    // ===================== HARDWARE =====================
    private DcMotorEx launcher;      // config name: "l"  (uses encoder, velocity control)
    private DcMotorEx intake;        // config name: "i"
    private CRServo windmillServo;   // config name: "t"
    private CRServo rightIntakeServo; // config name: "ri"
    private CRServo leftIntakeServo;  // config name: "li"

    // ===================== TUNABLE VALUES (TODO: fill in) =====================
    // Launcher velocity in encoder ticks per second (uses the encoder)
    private static final double LAUNCHER_VELOCITY           = 1080; // ticks/sec
    private static final double LAUNCHER_MIN_FEED_VELOCITY  = 1040; // windmill only runs at or above this speed

    // Intake motor powers (-1.0 to 1.0)
    private static final double INTAKE_ON_POWER      = 1.0;  // TODO tune
    private static final double INTAKE_REVERSE_POWER = 0.0;  // TODO (spit out)

    // Intake CR servo powers (-1.0 to 1.0)
    private static final double RIGHT_INTAKE_POWER = 1.0; // TODO tune / flip sign if wrong way
    private static final double LEFT_INTAKE_POWER  = 1.0; // TODO tune / flip sign if wrong way

    // Shooting timing (milliseconds)
    private static final double LAUNCHER_SPINUP_MS = 2000; // max time to wait for launcher to reach speed
    private static final double SHOOT_MS           = 2000; // windmill runs this long, all balls shoot at once

    // ==========================================================================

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
    // ===================== SHOOTING =====================
    // Waits while keeping the follower holding position
    private void waitWithLauncher(double ms) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < ms) {
            follower.update();
        }
    }

    // True when the launcher is fast enough to feed a ball
    private boolean launcherAtSpeed() {
        return launcher.getVelocity() >= LAUNCHER_MIN_FEED_VELOCITY;
    }

    // Spins the launcher up using the encoder and waits until it is at speed (or times out)
    private void spinUpLauncher() {
        launcher.setVelocity(LAUNCHER_VELOCITY);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive()
                && timer.milliseconds() < LAUNCHER_SPINUP_MS
                && !launcherAtSpeed()) {
            follower.update();
        }
    }

    // Shoots all balls: for SHOOT_MS, the windmill runs only while the
    // launcher is at or above LAUNCHER_MIN_FEED_VELOCITY. If the launcher
    // slows down after a shot, the windmill pauses until it recovers.
    private void shoot() {
        spinUpLauncher();

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < SHOOT_MS) {
            if (launcherAtSpeed()) {
                windmillServo.setPower(-1);
            } else {
                windmillServo.setPower(0);
            }
            follower.update();
        }

        windmillServo.setPower(0);
        launcher.setVelocity(0);
    }

    // Ivy command wrapper
    private Command shootBalls() {
        return instant(this::shoot);
    }

    // Makes sure the launcher and windmill are not moving
    private Command stopShooter() {
        return instant(() -> {
            windmillServo.setPower(0);
            launcher.setVelocity(0);
        });
    }

    // ===================== INTAKE COMMANDS =====================
    private Command intakeOn()      { return instant(() -> intake.setPower(INTAKE_ON_POWER)); }
    private Command intakeReverse() { return instant(() -> intake.setPower(INTAKE_REVERSE_POWER)); }
    private Command intakeOff()     { return instant(() -> intake.setPower(0)); }

    private Command intakeServosOn() {
        return instant(() -> {
            rightIntakeServo.setPower(RIGHT_INTAKE_POWER);
            leftIntakeServo.setPower(LEFT_INTAKE_POWER);
        });
    }

    private Command intakeServosOff() {
        return instant(() -> {
            rightIntakeServo.setPower(0);
            leftIntakeServo.setPower(0);
        });
    }

    // ===================== AUTONOMOUS ROUTINE =====================
    public Command autoRoutine() {
        return sequential(
                // ---- Path 1, then shoot ----
                follow(follower, path1()),
                intakeOn(),
                shootBalls(),

                // ---- Path 2 (launcher and windmill stopped) ----
                stopShooter(),
                intakeOff(),
                follow(follower, path2()),

                // ---- Path 3 (intake runs while driving) ----
                intakeOn(),
                intakeServosOn(),
                follow(follower, path3()),
                intakeOff(),        // intake motor and servos stop once path 3 ends
                intakeServosOff(),

                // ---- Path 4, then shoot ----
                follow(follower, path4()),
                intakeOn(),
                shootBalls(),

                // ---- Path 5 (launcher and windmill stopped) ----
                stopShooter(),
                intakeOff(),
                follow(follower, path5()),
                // TODO: actions after path 5

                // Safety: shut everything off at the end
                intakeOff(),
                intakeServosOff()
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        // ---- Hardware map (names must match your Robot Configuration) ----
        launcher = hardwareMap.get(DcMotorEx.class, "l");
        intake = hardwareMap.get(DcMotorEx.class, "i");
        windmillServo = hardwareMap.get(CRServo.class, "t");
        rightIntakeServo = hardwareMap.get(CRServo.class, "ri");
        leftIntakeServo = hardwareMap.get(CRServo.class, "li");

        // Flip these if a mechanism spins/moves the wrong way
        launcher.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        leftIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE); // usually one side is reversed

        // Launcher uses the encoder for velocity control
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Starting positions
        windmillServo.setPower(0);
        rightIntakeServo.setPower(0);
        leftIntakeServo.setPower(0);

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
            telemetry.addData("launcher velocity", launcher.getVelocity());
            telemetry.addData("launcher target", LAUNCHER_VELOCITY);
            telemetry.addData("intake power", intake.getPower());
            telemetry.addData("windmill power", windmillServo.getPower());
            telemetry.addData("right intake servo power", rightIntakeServo.getPower());
            telemetry.addData("left intake servo power", leftIntakeServo.getPower());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        // Make sure nothing keeps running if you hit stop early
        launcher.setVelocity(0);
        intake.setPower(0);
        windmillServo.setPower(0);
        rightIntakeServo.setPower(0);
        leftIntakeServo.setPower(0);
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