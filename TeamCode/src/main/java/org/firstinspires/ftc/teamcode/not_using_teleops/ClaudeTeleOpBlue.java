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

/*
 * ClaudeTeleOpBlue.java
 * Updated: December 7, 2026 (2026-12-07). Based on TeleOpBlue.java.
 *
 * WHAT THIS OPMODE DOES
 *   Driver-controlled TeleOp for the Blue alliance.
 *   - gamepad2 drives the mecanum base (left stick = move, right stick = turn).
 *   - Pedro Pathing tracks the robot pose. gamepad1 X resets the pose to the field corner.
 *   - The Limelight measures distance to the goal. The pipeline switches
 *     between near and far based on the robot's Y position.
 *   - The launcher speed is set from that distance. If the goal has never
 *     been seen, it uses the default speed.
 *   - gamepad1: A = intake on/off, Y = reverse on/off, right trigger = feed a shot,
 *     right bumper = default launcher speed, left bumper = ramp servos,
 *     dpad = trim launcher speed (right/left +-10, up/down +-30).
 *
 * WHAT CHANGED AND WHY
 *   1. Battery voltage correction (new).
 *      Battery voltage drops during a match. Lower voltage means the launcher
 *      motor has less power, so shots got weaker as the battery drained.
 *      The code now reads the battery voltage, smooths it, and scales the
 *      launcher F (feedforward) term by 12V / batteryVoltage. The transfer
 *      motor power is scaled the same way so balls feed at a steady speed.
 *      The correction is capped at a 10.5V floor so a dying battery is not
 *      pushed into a brownout. Telemetry warns when the battery is that low.
 *   2. Fixed the Y button bug.
 *      The Y check used "a" instead of "y", so Y did nothing. A and Y also
 *      shared one "running" flag, and the reverse block ran right after the
 *      forward block. That meant pressing A actually ran the intake in
 *      REVERSE. Now A and Y each have their own state, and turning one on
 *      turns the other off. Motor powers are set once per loop.
 *   3. Fixed the dpad launcher trim.
 *      The dpad changed LAUNCHER_TARGET_VELOCITY, but the next loop
 *      overwrote it with the distance-based value, so trims never stuck.
 *      Trim is now kept in its own variable and added on top.
 *   4. Small cleanups: launcher velocity is read once per loop for
 *      telemetry, and the TeleOp is renamed to "Claude TeleOp Blue".
 */

package org.firstinspires.ftc.teamcode.not_using_teleops;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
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

//@TeleOp(name = "Claude TeleOp Blue", group = "StarterBot")
public class ClaudeTeleOpBlue extends OpMode {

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

    // ---------------- Intake state (A = forward, Y = reverse) ----------------
    private boolean lastA = false;
    private boolean lastY = false;
    private boolean intakeOn = false;
    private boolean reverseOn = false;

    // ---------------- Launcher PIDF ----------------
    // F is the value tuned at NOMINAL_VOLTAGE. The F actually sent to the
    // motor is scaled by battery voltage (see updateVoltage()).
    private double P = 36.0;
    private double I = 0.0;
    private double D = 0.0;
    private double F = 12.5;

    // ---------------- Voltage correction ----------------
    // Set NOMINAL_VOLTAGE to the battery voltage F was tuned at.
    // Best practice: re-tune F with this correction running.
    private static final double NOMINAL_VOLTAGE = 12.0;
    private static final double MIN_VOLTAGE = 10.5;       // caps the boost at 12 / 10.5 = 1.14x
    private static final double VOLTAGE_ALPHA = 0.2;      // smoothing, 0..1 (lower = smoother)
    private static final long VOLTAGE_READ_MS = 200;      // how often to read the battery
    private static final double F_UPDATE_THRESHOLD = 0.1; // only resend PIDF if F changed this much

    private List<VoltageSensor> voltageSensors;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double filteredVoltage = NOMINAL_VOLTAGE;
    private double appliedF = Double.NaN;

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
    private static final int DEFAULT_LAUNCHER_VELOCITY = 1220;
    public int LAUNCHER_TARGET_VELOCITY = DEFAULT_LAUNCHER_VELOCITY;
    private int launcherTrim = 0;  // dpad adjustment, added on top of the distance-based speed
    private double CAMERA_HEIGHT_CM = 39.37;
    private double CAMERA_ANGLE = 41;
    private double GOAL_Height = 129.54;
    private double distance = 0;   // last known distance to goal (0 = never seen it)

    // ---------------- Drive (kept as fields for telemetry) ----------------
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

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

        // Voltage correction: take a first reading and apply the scaled F right away.
        voltageSensors = hardwareMap.getAll(VoltageSensor.class);
        filteredVoltage = readBatteryVoltage();
        applyLauncherPIDF(true);
        voltageTimer.reset();

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Battery", "%.2f V", filteredVoltage);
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

        // 2. Update battery voltage (only reads the hub every VOLTAGE_READ_MS).
        updateVoltage();

        // 3. Reset pose with X (field corner).
        if (gamepad1.x) {
            follower.setPose(poseFactory.of(139.043402778, 8.35243055556, 180));
        }

        // 4. Intake, transfer, and gate.
        updateIntake();

        if (gamepad1.left_bumper) {
            rightRampServo.setPosition(0.985);
            leftRampServo.setPosition(0.015);
        } else {
            rightRampServo.setPosition(0.5);
            leftRampServo.setPosition(0.5);
        }

        // 5. Switch Limelight pipeline ONLY when it needs to change.
        updatePipeline();

        // 6. Read the Limelight and work out launcher speed.
        LLResult llResult = limelight3A.getLatestResult();
        if (llResult != null && llResult.isValid()) {
            distance = getDistance(llResult.getTy());
            telemetry.addData("Distance", distance);
        } else {
            telemetry.addData("No Valid Target", "Found");
        }

        int baseVelocity = (distance != 0)
                ? (int) distancetoshooterRPM(distance)
                : DEFAULT_LAUNCHER_VELOCITY;
        LAUNCHER_TARGET_VELOCITY = Math.max(0, baseVelocity + launcherTrim);

        // 7. Drive.
        mecanumDrive(gamepad2.left_stick_y, -gamepad2.left_stick_x, -gamepad2.right_stick_x);

        // 8. Launcher.
        launch();

        // 9. Telemetry.
        double launcherVelocity = launcher.getVelocity();
        telemetry.addData("Front", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        telemetry.addData("Back", "left (%.2f), right (%.2f)", leftBackPower, rightBackPower);
        telemetry.addData("Intake", intakeOn ? "FORWARD" : (reverseOn ? "REVERSE" : "OFF"));
        telemetry.addData("Launcher Target", LAUNCHER_TARGET_VELOCITY);
        telemetry.addData("Launcher Trim", launcherTrim);
        telemetry.addData("Launcher Velocity", "%5f", launcherVelocity);
        telemetry.addData("Launcher RPM", "%5f", launcherVelocity * 60 / 28);
        telemetry.addData("Battery", "%.2f V", filteredVoltage);
        telemetry.addData("Launcher F (applied)", "%.2f", appliedF);
        if (filteredVoltage < MIN_VOLTAGE) {
            telemetry.addData("WARNING", "Battery low (%.2f V). Swap battery.", filteredVoltage);
        }
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Pipeline", currentPipeline);
        telemetry.update();
    }

    // ---------------- Intake ----------------

    private void updateIntake() {
        // A toggles forward intake. Y toggles reverse. Turning one on turns the other off.
        boolean a = gamepad1.a;
        if (a && !lastA) {
            intakeOn = !intakeOn;
            if (intakeOn) reverseOn = false;
        }
        lastA = a;

        boolean y = gamepad1.y;
        if (y && !lastY) {
            reverseOn = !reverseOn;
            if (reverseOn) intakeOn = false;
        }
        lastY = y;

        double intakePower = 0;
        double transferPower = 0;

        if (intakeOn) {
            intakePower = 1;
            transferPower = 0.5;
        } else if (reverseOn) {
            intakePower = -1;
            transferPower = -1;
        }

        // Right trigger feeds a shot. It overrides the toggles while held.
        if (gamepad1.right_trigger > 0.5) {
            intakePower = 1;
            transferPower = 1;
            gateServo.setPosition(0.4);
        } else {
            gateServo.setPosition(0.62);
        }

        // Set each motor once per loop. Transfer is voltage-corrected so feed speed stays steady.
        intake.setPower(intakePower);
        transfer.setPower(compensate(transferPower));
    }

    // ---------------- Voltage correction ----------------

    /** Lowest positive reading across all hubs. Falls back to nominal if none. */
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

    // ---------------- Limelight ----------------

    private void updatePipeline() {
        int wanted = (robotPose.y() > PIPELINE_SWITCH_Y) ? FAR_PIPELINE : NEAR_PIPELINE;
        if (wanted != currentPipeline) {
            limelight3A.pipelineSwitch(wanted);
            currentPipeline = wanted;
        }
    }

    public double distancetoshooterRPM(double distance) {
        //return (8.0108 * distance) + 807.32493;
        return (5.58115 * distance) + 561.82984;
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

    // ---------------- Drive ----------------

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

    // ---------------- Launcher ----------------

    void launch() {
        // The ONLY place the launcher velocity gets set each loop.
        if (gamepad1.right_bumper) {
            launcher.setVelocity(DEFAULT_LAUNCHER_VELOCITY);
        } else {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        }

        // Dpad trims are stored separately so the distance calculation does not erase them.
        if (gamepad1.dpadRightWasPressed()) launcherTrim += 10;
        if (gamepad1.dpadUpWasPressed())    launcherTrim += 30;
        if (gamepad1.dpadLeftWasPressed())  launcherTrim -= 10;
        if (gamepad1.dpadDownWasPressed())  launcherTrim -= 30;
    }
}