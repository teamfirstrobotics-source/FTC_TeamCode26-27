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
import com.qualcomm.hardware.limelightvision.LLResult;      // NEW: Limelight result
import com.qualcomm.hardware.limelightvision.Limelight3A;   // NEW: Limelight camera
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;    // NEW: launcher PIDF
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;              // NEW: timer for the spin-up wait

import org.firstinspires.ftc.teamcode.pedro.Constants;

//@Autonomous(name = "AutoPath", group = "Autonomous")
public class ClaudeTwoAndAHalfTipRedAuton extends LinearOpMode {

    private Follower follower;
    private DcMotorEx launcher = null; // config l
    private DcMotor intake = null; // config i
    private DcMotor transfer = null; // config - t
    private Servo rightRampServo = null; // config - rr
    private Servo leftRampServo = null; // config - lr
    private Servo gateServo = null; // config - gs
    private Limelight3A limelight = null; // NEW: config - limelight

    // Backup speed. Used if the Limelight cannot see the goal.
    private double SHOOTER_TARGET_VELOCITY = 1250;
    private double SHOOTER_MIN_VELOCITY = 1200;

    // ---------------- NEW: Limelight regression settings ----------------
    // IMPORTANT: use the SAME numbers your TeleOp uses to work out distance.
    // Your regression was made with those numbers, so they must match.
    private final double LIMELIGHT_HEIGHT_IN = 12.0;  // height of the camera lens off the floor (inches)
    private final double LIMELIGHT_ANGLE_DEG = 20.0;  // how far the camera is tilted up (degrees)
    private final double GOAL_HEIGHT_IN = 38.0;       // height of the AprilTag / target (inches)

    // Your regression: velocity = (8.0108 * distance) + 740
    private final double REGRESSION_SLOPE = 8.0108;
    private final double REGRESSION_OFFSET = 740;

    // Safety cap so a bad reading can never spin the flywheel crazy fast.
    private final double SHOOTER_MAX_VELOCITY = 2000;

    // The flywheel counts as "ready" when it is within this much of the target.
    private final double VELOCITY_TOLERANCE = 40;

    // Longest we will wait for the flywheel to spin up before shooting anyway (seconds).
    private final double SPINUP_TIMEOUT_SEC = 1.5;

    // Last values, saved so we can show them on telemetry.
    private double lastDistance = 0;
    private double lastTargetVelocity = 0;

    // NEW: Launcher PIDF coefficients.
    // PLACEHOLDERS. Tune these after the flywheel weights are on.
    // F = feedforward. Gets the flywheel close to the target speed on its own.
    // P = pushes harder when the flywheel is below the target speed.
    // I and D usually stay at 0 for a flywheel.
    private final double LAUNCHER_P = 10.0;
    private final double LAUNCHER_I = 0.0;
    private final double LAUNCHER_D = 0.0;
    private final double LAUNCHER_F = 14.0;

    // NEW: pipeline switching based on where the robot is on the field.
    private final double PIPELINE_SWITCH_Y = 70.75; // the y line that decides the pipeline
    private final int PIPELINE_FAR = 5;             // used when y is GREATER than 70.75
    private final int PIPELINE_NEAR = 4;            // used when y is LESS THAN OR EQUAL to 70.75
    private int currentPipeline = -1;               // -1 means "not set yet"
    // ---------------------------------------------------------------------

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(57.7762, 9.3815, -90);
    private final Pose path1 = poseFactory.of(9.6227, 12.318, -90);
    private final Pose point2Start = poseFactory.of(9.6227, 12.318, -90);
    private final Pose point2 = poseFactory.of(8.6779, 7.9036, -90);
    private final Pose point3Start = poseFactory.of(8.6779, 7.9036, -90);
    private final Pose point3 = poseFactory.of(59.0222, 127.2529, 90);
    private final Pose point3Control1 = poseFactory.of(24.1557, 95.3948, 0);
    private final Pose point4Start = poseFactory.of(59.0222, 127.2529, 90);
    private final Pose point4 = poseFactory.of(15.5854, 46.0852, 180);
    private final Pose point4Control1 = poseFactory.of(27.3696, 100.9538, 0);
    private final Pose point5Start = poseFactory.of(15.5854, 46.0852, 180);
    private final Pose point5 = poseFactory.of(12.4816, 45.6493, 180);
    private final Pose point6Start = poseFactory.of(12.4816, 45.6493, 180);
    private final Pose point6 = poseFactory.of(59.6361, 127.4794, 90);
    private final Pose point6Control1 = poseFactory.of(26.0755, 109.6879, 0);
    private final Pose point7Start = poseFactory.of(59.6361, 127.4794, 90);
    private final Pose point7 = poseFactory.of(46.6576, 128.5024, 90);
    private final Pose point8Start = poseFactory.of(46.6576, 128.5024, 90);
    private final Pose point8 = poseFactory.of(44.6055, 129.1027, 90);
    private final Pose point9Start = poseFactory.of(44.6055, 129.1027, 90);
    private final Pose point9 = poseFactory.of(56.2813, 127.9822, 90);
    private final Pose point10Start = poseFactory.of(56.2813, 127.9822, 90);
    private final Pose point10 = poseFactory.of(14.2054, 122.1485, 0);
    private final Pose point10Control1 = poseFactory.of(41.9267, 117.4132, 0);

    // Autonomous routine (unchanged)
    public Command autoRoutine() {
        return sequential(
                //------Path 1------
                shootBalls(),
                stopShooter(),
                follow(follower, path1()),

                //------Path 2------
                intakeOn(),
                follow(follower, path2()),
                intakeOff(),

                //------Path 3------
                follow(follower, path3()),
                shootBalls(),
                stopShooter(),

                //------Path 4------
                follow(follower, path4()),
                lowerRamp(),

                //------Path 5------
                intakeOn(),
                follow(follower, path5()),
                raiseRamp(),
                intakeOff(),

                //------Path 6------
                follow(follower, path6()),
                shootBalls(),
                stopShooter(),

                //------Path 7------
                follow(follower, path7()),
                lowerRamp(),

                //------Path 8------
                intakeOn(),
                follow(follower, path8()),
                raiseRamp(),
                intakeOff(),

                //------Path 9------
                follow(follower, path9()),
                shootBalls(),
                stopShooter(),

                //------Path 10------
                follow(follower, path10()),
                stopAll()

        );
    }

    private Command startAll() {
        return instant(() -> {
            launcher.setVelocity(SHOOTER_MIN_VELOCITY);
        });
    }

    // ---------------- NEW: Limelight helper methods ----------------

    // Step 1: Look at the goal and work out how far away it is (inches).
    // Returns -1 if the Limelight cannot see the goal.
    private double getDistanceToGoal() {
        LLResult result = limelight.getLatestResult();

        // No result, or no target in view. Tell the caller we failed.
        if (result == null || !result.isValid()) {
            return -1;
        }

        // ty = how many degrees the target is above (+) or below (-) the crosshair.
        double ty = result.getTy();

        // Total angle from flat ground up to the target.
        double angleToGoalRad = Math.toRadians(LIMELIGHT_ANGLE_DEG + ty);

        // Basic trig: distance = height difference / tan(angle).
        return (GOAL_HEIGHT_IN - LIMELIGHT_HEIGHT_IN) / Math.tan(angleToGoalRad);
    }

    // Step 2: Turn the distance into a flywheel speed using the regression.
    private double getShooterVelocity() {
        double distance = getDistanceToGoal();
        lastDistance = distance;

        // If the Limelight could not see the goal, use the old fixed speed.
        if (distance <= 0) {
            lastTargetVelocity = SHOOTER_TARGET_VELOCITY;
            return SHOOTER_TARGET_VELOCITY;
        }

        // Your regression equation.
        double velocity = (REGRESSION_SLOPE * distance) + REGRESSION_OFFSET;

        // Safety cap.
        velocity = Math.min(velocity, SHOOTER_MAX_VELOCITY);

        lastTargetVelocity = velocity;
        return velocity;
    }
    // NEW: Pick the Limelight pipeline from the robot's y position.
    // Only sends the switch command when the pipeline actually needs to change,
    // so we are not telling the Limelight to switch 50 times a second.
    private void updatePipeline() {
        double y = follower.pose().y();

        int wantedPipeline;
        if (y > PIPELINE_SWITCH_Y) {
            wantedPipeline = PIPELINE_FAR;   // y greater than 70.75 -> pipeline 5
        } else {
            wantedPipeline = PIPELINE_NEAR;  // y 70.75 or less -> pipeline 4
        }

        if (wantedPipeline != currentPipeline) {
            limelight.pipelineSwitch(wantedPipeline);
            currentPipeline = wantedPipeline;
        }
    }
    // ----------------------------------------------------------------

    // CHANGED: speed now comes from the Limelight regression,
    // and we wait until the flywheel is actually up to speed before feeding.
    private Command shootBalls() {
        return instant(() -> {
            // 1. Read the Limelight and work out the speed we need.
            double targetVelocity = getShooterVelocity();
            launcher.setVelocity(targetVelocity);

            // 2. Wait until the flywheel reaches that speed.
            //    The timer stops us waiting forever if something is wrong.
            ElapsedTime spinUpTimer = new ElapsedTime();
            while (opModeIsActive()
                    && launcher.getVelocity() < targetVelocity - VELOCITY_TOLERANCE
                    && spinUpTimer.seconds() < SPINUP_TIMEOUT_SEC) {
                sleep(10);
            }

            // 3. Feed the balls (same as before).
            transfer.setPower(1);
            intake.setPower(1);
            gateServo.setPosition(0.94);
            sleep(1000);
        });
    }

    private Command stopShooter() {
        return instant(() -> {
            launcher.setVelocity(1100);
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

        // ---------------- NEW: hardware setup ----------------
        // These were missing before, so every motor and servo was null
        // and the auton would have crashed on the first shot.
        // Names match the comments next to each variable.
        launcher = hardwareMap.get(DcMotorEx.class, "l");
        intake = hardwareMap.get(DcMotor.class, "i");
        transfer = hardwareMap.get(DcMotor.class, "t");
        rightRampServo = hardwareMap.get(Servo.class, "rr");
        leftRampServo = hardwareMap.get(Servo.class, "lr");
        gateServo = hardwareMap.get(Servo.class, "gs");

        // setVelocity() only works when the motor uses its encoder.
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // NEW: apply the launcher PIDF so setVelocity() uses our values.
        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F));

        // If your TeleOp sets motor directions (setDirection),
        // copy those lines here too so the robot behaves the same.

        // Limelight setup.
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();
        updatePipeline(); // CHANGED: pick pipeline 4 or 5 from the start pose (was pipeline 0)
        // ------------------------------------------------------

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            updatePipeline(); // NEW: switch pipeline 4/5 based on odometry y
            Scheduler.execute();

            telemetry.addData("Pipeline", currentPipeline); // NEW
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            // NEW: see what the Limelight and shooter are doing.
            telemetry.addData("LL distance (in)", lastDistance);
            telemetry.addData("Target velocity", lastTargetVelocity);
            telemetry.addData("Actual velocity", launcher.getVelocity());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        limelight.stop(); // NEW: turn the Limelight off when auton ends
    }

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
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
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
        return Paths.curve(point10Start, point10Control1, point10).linear(point10Start, point10);
    }
}

 */