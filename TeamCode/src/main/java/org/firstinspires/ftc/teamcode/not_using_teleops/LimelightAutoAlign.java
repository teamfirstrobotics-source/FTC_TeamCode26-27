/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

/*package org.firstinspires.ftc.teamcode.not_using_teleops;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

//@TeleOp(name = "Limelight Auto Align", group = "StarterBot")
public class LimelightAutoAlign extends OpMode {

    // ---------------- Hardware ----------------
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo windmillServo = null;
    private Servo gateServo = null;
    private Servo leftRampServo = null;
    private Servo rightRampServo = null;
    private Limelight3A limelight3A;

    private double P = 52.5;
    private double I = 0.0;
    private double D = 0.0;
    private double F = 18;

    // ---------------- Pedro / odometry ----------------
    private final PoseFactory poseFactory = PoseFactory.degrees();
    public Pose startPose = poseFactory.of(13.0554, 117.0758, 180);
    private Follower follower;
    private Pose robotPose;

    // ---------------- Limelight pipeline switching ----------------
    private static final double PIPELINE_SWITCH_Y = 70.75;
    private static final int FAR_PIPELINE = 1;   // used when y > 70.75
    private static final int NEAR_PIPELINE = 0;  // used when y <= 70.75
    private int currentPipeline = -1;            // -1 = nothing set yet, forces first switch

    // ---------------- Auto-turn "search" (NEW) ----------------
    // Gamepad 2 Y starts a search. The robot spins in place until the
    // Limelight sees a target on the search pipeline, then it stops.
    private static final int SEARCH_NEAR_PIPELINE = 2; // used when y < 70.75
    private static final int SEARCH_FAR_PIPELINE = 3;  // used when y >= 70.75
    // Turn speed while searching. Slow enough that the camera can catch the
    // target before the robot spins past it. If the robot turns the wrong
    // way, change this to -0.3.
    private static final double SEARCH_TURN_POWER = 0.3;
    private boolean searchingForTarget = false;  // true while the robot is auto-turning
    private boolean previousGamepad2Y = false;   // Y state from last loop, to catch a new press

    // ---------------- Launcher ----------------
    private static final int DEFAULT_LAUNCHER_VELOCITY = 1220;
    public int LAUNCHER_TARGET_VELOCITY = DEFAULT_LAUNCHER_VELOCITY;

    private double CAMERA_HEIGHT_CM = 35.5;
    private double CAMERA_ANGLE = 48;
    private double GOAL_Height = 126.12161339;
    private double distance = 0;   // last known distance to goal (0 = never seen it)

    // ---------------- Drive / intake (kept as fields for telemetry) ----------------
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;
    double intakePower;

    @Override
    public void init() {
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");

        leftFrontDrive = hardwareMap.get(DcMotor.class, "lf");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rf");
        leftBackDrive = hardwareMap.get(DcMotor.class, "lb");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rb");
        intake = hardwareMap.get(DcMotor.class, "i");
        launcher = hardwareMap.get(DcMotorEx.class, "l");
        windmillServo = hardwareMap.get(CRServo.class, "t");
        gateServo = hardwareMap.get(Servo.class, "gs");
        leftRampServo = hardwareMap.get(Servo.class, "lr");
        rightRampServo = hardwareMap.get(Servo.class, "rr");

        // Create the follower FIRST. Pedro sets drive motor directions and modes
        // from the Constants file when it is created.
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        robotPose = startPose;

        // Now set ALL FOUR drive directions ourselves, AFTER the follower,
        // so ours are the ones that stick. These match what worked before
        // the follower was added (left = default FORWARD, right = REVERSE).
        leftFrontDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P,I,D,F));

        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setPower(0);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void init_loop() {
    }

    @Override
    public void start() {
        limelight3A.start();
        follower.setPose(startPose);
    }

    @Override
    public void loop() {
        // 1. Update odometry ONCE per loop, then read the pose.
        follower.update();
        robotPose = follower.pose();

        // 2. Reset pose with X (field corner).
        if (gamepad1.x) {
            follower.setPose(poseFactory.of(139.043402778, 8.35243055556, 180));
        }

        // NEW: Gamepad 2 Y starts (or cancels) the auto-turn search.
        // We only react on the loop where Y goes from "not pressed" to "pressed".
        // Without this check, holding Y for half a second would flip the
        // search on and off dozens of times.
        if (gamepad2.y && !previousGamepad2Y) {
            searchingForTarget = !searchingForTarget;
        }
        previousGamepad2Y = gamepad2.y;

        // 3. Switch Limelight pipeline ONLY when it needs to change.
        //    (Now also picks pipeline 2 or 3 while searching.)
        updatePipeline();

        // 4. Read the Limelight.
        LLResult llResult = limelight3A.getLatestResult();
        if (searchingForTarget) {
            // NEW: While searching, we only care about "can it see the target?"
            // We also check the result came from the search pipeline. Right
            // after a pipeline switch, the Limelight can still hand back one
            // or two old results from the previous pipeline. Without this
            // check, an old result could stop the search instantly.
            if (llResult != null && llResult.isValid()
                    && llResult.getPipelineIndex() == currentPipeline) {
                searchingForTarget = false;  // found it, stop turning
            }
        } else if (llResult != null && llResult.isValid()) {
            // Normal driving: same distance code as before.
            distance = getDistance(llResult.getTy());
            telemetry.addData("Distance", distance);
        } else {
            telemetry.addData("No Valid Target", "Found");
        }

        if (distance != 0) {
            LAUNCHER_TARGET_VELOCITY = (int) distancetoshooterRPM(distance);
        } else {
            LAUNCHER_TARGET_VELOCITY = DEFAULT_LAUNCHER_VELOCITY;
        }

        // 5. Drive.
        if (searchingForTarget) {
            // NEW: no forward, no strafe, just spin in place.
            mecanumDrive(0, 0, SEARCH_TURN_POWER);
        } else {
            mecanumDrive(gamepad2.left_stick_y, -gamepad2.left_stick_x, -gamepad2.right_stick_x);
        }

        // 6. Intake + launcher.
        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
        launch();
        intake.setPower(intakePower);

        // 7. Telemetry (no network calls in here).
        telemetry.addData("Front", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        telemetry.addData("Back", "left (%.2f), right (%.2f)", leftBackPower, rightBackPower);
        telemetry.addData("Triggers", "left (%.2f), right (%.2f)", gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("Launcher Target", LAUNCHER_TARGET_VELOCITY);
        telemetry.addData("Launcher Velocity", "%5f", launcher.getVelocity());
        telemetry.addData("Launcher RPM", "%5f", launcher.getVelocity() * 60 / 28);
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Pipeline", currentPipeline);
        telemetry.addData("Searching For Target", searchingForTarget);  // NEW
        telemetry.update();
    }

    private void updatePipeline() {
        int wanted;
        if (searchingForTarget) {
            // NEW: search pipelines. Note >= here, as requested.
            wanted = (robotPose.y() >= PIPELINE_SWITCH_Y) ? SEARCH_FAR_PIPELINE : SEARCH_NEAR_PIPELINE;
        } else {
            // Unchanged: normal pipelines 0 and 1.
            wanted = (robotPose.y() > PIPELINE_SWITCH_Y) ? FAR_PIPELINE : NEAR_PIPELINE;
        }
        if (wanted != currentPipeline) {
            limelight3A.pipelineSwitch(wanted);
            currentPipeline = wanted;
        }
    }

    //public double distancetoshooterRPM(double distance) {
    //    return (8.0108 * distance) + 807.32493;
    //}
    public double distancetoshooterRPM(double distance) { return (8.0108 * distance) + 700;}
    private double getDistance(double ty) {
        double angleToTarget = CAMERA_ANGLE + ty;
        double heightDifference = GOAL_Height - CAMERA_HEIGHT_CM;
        return heightDifference / Math.tan(Math.toRadians(angleToTarget));
    }

    @Override
    public void stop() {
        limelight3A.stop();
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    void launch() {
        // The ONLY place the launcher velocity gets set each loop.
        if (gamepad1.right_bumper) {
            launcher.setVelocity(DEFAULT_LAUNCHER_VELOCITY);
        } else {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        }

        if (gamepad1.a) {
            windmillServo.setPower(1);
        } else {
            windmillServo.setPower(0);
        }
    }
}

 */