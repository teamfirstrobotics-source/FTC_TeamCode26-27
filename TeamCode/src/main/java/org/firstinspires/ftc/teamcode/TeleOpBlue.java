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

package org.firstinspires.ftc.teamcode;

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
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@TeleOp(name = "TeleOp Blue Alliance", group = "StarterBot")
public class TeleOpBlue extends OpMode {

    // ---------------- Hardware ----------------
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private DcMotor transfer = null;
    private Servo gateServo = null;
    private Servo leftRampServo = null;
    private Servo rightRampServo = null;
    private Limelight3A limelight3A;
    private boolean lastA = false;
    private boolean lastY = false;
    private boolean intakeOn = false;
    private boolean reverseOn = false;
    private boolean running = false;

    private double P = 66.0;
    private double I = 0.0;
    private double D = 0.5;
    private double F = 12.5;

    // ---------------- Pedro / odometry ----------------
    private final PoseFactory poseFactory = PoseFactory.degrees();
    public Pose startPose = poseFactory.of(128.4446, 24.4242, 180);
    private Follower follower;
    private Pose robotPose;

    // ---------------- Limelight pipeline switching ----------------
    private static final double PIPELINE_SWITCH_Y = 70.75;
    private static final int FAR_PIPELINE = 1;   // used when y > 70.75
    private static final int NEAR_PIPELINE = 0;  // used when y <= 70.75
    private int currentPipeline = -1;            // -1 = nothing set yet, forces first switch

    // ---------------- Launcher ----------------
    private static final double NOMINAL_VOLTAGE = 12.8;
    private static final double MIN_VOLTAGE = 10.0;
    private static final double VOLTAGE_ALPHA = 0.2;
    private static final long VOLTAGE_READ_MS = 200;
    private static final double F_UPDATE_THRESHOLD = 0.1;
    private List<VoltageSensor> voltageSensors;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double filteredVoltage = NOMINAL_VOLTAGE;
    private double appliedF = Double.NaN;
    private static final int DEFAULT_LAUNCHER_VELOCITY = 1220;
    public int LAUNCHER_TARGET_VELOCITY = DEFAULT_LAUNCHER_VELOCITY;
    private double CAMERA_HEIGHT_CM = 39.37;
    private double CAMERA_ANGLE = 41;
    private double GOAL_Height = 129.54;
    private double RPM_SLOPE = 5.58115;
    private double RPM_INTERCEPT = 561.82984;
    private double distance = 0;   // last known distance to goal (0 = never seen it)

    // ---------------- Drive / intake (kept as fields for telemetry) ----------------
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;
    //double intakePower;

    @Override
    public void init() {
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        leftFrontDrive = hardwareMap.get(DcMotor.class, "lf");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rf");
        leftBackDrive = hardwareMap.get(DcMotor.class, "lb");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rb");
        intake = hardwareMap.get(DcMotor.class, "i");
        launcher = hardwareMap.get(DcMotorEx.class, "l");
        transfer = hardwareMap.get(DcMotor.class, "t");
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

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P,I,D,F));

        voltageSensors = hardwareMap.getAll(VoltageSensor.class);
        filteredVoltage = readBatteryVoltage();
        applyLauncherPIDF(true);
        voltageTimer.reset();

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

        updateVoltage();   // add this

        // 2. Reset pose with X (field corner).
        if (gamepad1.x) {
            follower.setPose(poseFactory.of(139.043402778, 8.35243055556, 180));
        }

        boolean a = gamepad1.a;
        if (a && !lastA) { intakeOn = !intakeOn; if (intakeOn) reverseOn = false; }
        lastA = a;

        boolean y = gamepad1.y;
        if (y && !lastY) { reverseOn = !reverseOn; if (reverseOn) intakeOn = false; }
        lastY = y;

        double intakePower = 0, transferPower = 0;
        if (intakeOn)       { intakePower = 1;  transferPower = 0.5; }
        else if (reverseOn) { intakePower = -1; transferPower = -1; }

        if (gamepad1.right_trigger > 0.5) {
            intakePower = 1;
            transferPower = 1;
            gateServo.setPosition(0.62);
        } else {
            gateServo.setPosition(0.4);
        }

        intake.setPower(intakePower);
        transfer.setPower(compensate(transferPower));

        if (gamepad1.left_bumper) {
            rightRampServo.setPosition(0.985);
            leftRampServo.setPosition(0.015);
        } else {
            rightRampServo.setPosition(0.5);
            leftRampServo.setPosition(0.5);
        }

        // 3. Switch Limelight pipeline ONLY when it needs to change.
        updatePipeline();

        // 4. Read the Limelight and work out launcher speed.
        LLResult llResult = limelight3A.getLatestResult();
        if (llResult != null && llResult.isValid()) {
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
        mecanumDrive(gamepad2.left_stick_y, -gamepad2.left_stick_x, -gamepad2.right_stick_x);

        // 6. Intake + launcher.
        //intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
        launch();
        //intake.setPower(intakePower);

        // 7. Telemetry (no network calls in here).
        telemetry.addData("Front", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        telemetry.addData("Back", "left (%.2f), right (%.2f)", leftBackPower, rightBackPower);
        //telemetry.addData("Triggers", "left (%.2f), right (%.2f)", gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("Launcher Target", LAUNCHER_TARGET_VELOCITY);
        telemetry.addData("Launcher Velocity", "%5f", launcher.getVelocity());
        telemetry.addData("Launcher RPM", "%5f", launcher.getVelocity() * 60 / 28);
        telemetry.addData("Launcher F (applied)", "%.2f", appliedF);
        if (filteredVoltage < MIN_VOLTAGE) {
            telemetry.addData("WARNING", "Battery low (%.2f V). Swap battery.", filteredVoltage);
        }
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Pipeline", currentPipeline);
        telemetry.addData("Battery", "%.2f V", filteredVoltage);
        telemetry.addData("RPM Intercept", "%.2f", RPM_INTERCEPT);
        telemetry.update();
    }

    private void updatePipeline() {
        int wanted = (robotPose.y() > PIPELINE_SWITCH_Y) ? FAR_PIPELINE : NEAR_PIPELINE;
        if (wanted != currentPipeline) {
            limelight3A.pipelineSwitch(wanted);
            currentPipeline = wanted;
        }
    }

    public double distancetoshooterRPM(double distance) {
        //return (8.0108 * distance) + 807.32493;
        return (RPM_SLOPE * distance) + RPM_INTERCEPT;
    }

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

    private double readBatteryVoltage() {
        double min = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : voltageSensors) {
            double v = sensor.getVoltage();
            if (v > 0) min = Math.min(min, v);
        }
        return (min == Double.POSITIVE_INFINITY) ? NOMINAL_VOLTAGE : min;
    }

    /** Reads the battery every VOLTAGE_READ_MS, smooths it, and updates launcher F if needed. */
    private void updateVoltage() {
        if (voltageTimer.milliseconds() < VOLTAGE_READ_MS) return;
        voltageTimer.reset();

        double raw = readBatteryVoltage();
        filteredVoltage += VOLTAGE_ALPHA * (raw - filteredVoltage);
        applyLauncherPIDF(false);
    }

    /** 12V / battery voltage, with the battery floored at MIN_VOLTAGE. */
    private double voltageScale() {
        return NOMINAL_VOLTAGE / Math.max(filteredVoltage, MIN_VOLTAGE);
    }

    /** Scales an open-loop motor power for battery voltage. */
    private double compensate(double power) {
        return Range.clip(power * voltageScale(), -1.0, 1.0);
    }

    /**
     * Sends PIDF to the launcher with F scaled for battery voltage.
     * Only resends when F changes enough, because each send is a hub call.
     */
    private void applyLauncherPIDF(boolean force) {
        double scaledF = F * voltageScale();
        if (force || Double.isNaN(appliedF) || Math.abs(scaledF - appliedF) > F_UPDATE_THRESHOLD) {
            launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(P, I, D, scaledF));
            appliedF = scaledF;
        }
    }

    void launch() {
        // The ONLY place the launcher velocity gets set each loop.
        if (gamepad1.right_bumper) {
            launcher.setVelocity(DEFAULT_LAUNCHER_VELOCITY);
        } else {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        }

        if (gamepad1.dpadRightWasPressed()) {
            RPM_INTERCEPT += 10;
        }

        if (gamepad1.dpadUpWasPressed()) {
            RPM_INTERCEPT += 30;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            RPM_INTERCEPT -= 10;
        }

        if (gamepad1.dpadDownWasPressed()) {
            RPM_INTERCEPT -= 30;
        }
    }
}