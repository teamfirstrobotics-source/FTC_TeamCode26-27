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
import com.qualcomm.robotcore.hardware.VoltageSensor; // NEW: lets us read the battery voltage
import com.qualcomm.robotcore.util.ElapsedTime;       // NEW: a stopwatch, used to update F every 0.25 seconds

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Claude TeleOp Blue Alliance", group = "StarterBot")
public class VoltageCorrection extends OpMode {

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
    private boolean running = false;

    // NEW: your new PIDF numbers for the flywheel (launcher).
    // F is the value for a full 12 volt battery. Voltage correction raises it when the battery sags.
    private double P = 27.5;
    private double I = 0.0;
    private double D = 1.0;
    private double F = 13.5;

    // ---------------- NEW: Voltage correction ----------------
    private VoltageSensor batteryVoltage;                  // NEW: the hub's built-in battery sensor
    private ElapsedTime voltageTimer = new ElapsedTime();  // NEW: counts time so we only update F every 0.25 seconds
    private double correctedF = F;                         // NEW: F after voltage correction (shown on telemetry)

    // ---------------- NEW: Limelight auto align ----------------
    private boolean aligning = false;       // NEW: true while the robot is turning to find the goal
    private boolean lastA2 = false;         // NEW: was gamepad2 A pressed last loop? (so one press = one click)
    private double ALIGN_TURN_SPEED = 0.3;  // NEW: how fast the robot turns while searching. Make it negative to turn the other way.

    // ---------------- Pedro / odometry ----------------
    private final PoseFactory poseFactory = PoseFactory.degrees();
    public Pose startPose = poseFactory.of(128.4446, 24.4242, 180);
    private Follower follower;
    private Pose robotPose;

    // ---------------- Limelight pipeline switching ----------------
    private static final double PIPELINE_SWITCH_Y = 70.75;
    private static final int FAR_PIPELINE = 3;   // NEW: changed to 3. Used when y > 70.75
    private static final int NEAR_PIPELINE = 2;  // NEW: changed to 2. Used when y <= 70.75
    private int currentPipeline = -1;            // -1 = nothing set yet, forces first switch

    // ---------------- Launcher ----------------
    private static final int DEFAULT_LAUNCHER_VELOCITY = 1220;
    public int LAUNCHER_TARGET_VELOCITY = DEFAULT_LAUNCHER_VELOCITY;
    private double CAMERA_HEIGHT_CM = 37.78;
    private double CAMERA_ANGLE = 48;
    private double GOAL_Height = 126.12161339;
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

        // NEW: get the battery sensor. Every hub has one built in, so nothing to add to your config.
        batteryVoltage = hardwareMap.voltageSensor.iterator().next();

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
        updateLauncherPIDF(); // NEW: sends P, I, D and the battery-corrected F to the launcher (method is near the bottom)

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
        voltageTimer.reset(); // NEW: start the voltage stopwatch at zero
    }

    @Override
    public void loop() {
        // 1. Update odometry ONCE per loop, then read the pose.
        follower.update();
        robotPose = follower.pose();

        // NEW: voltage correction. Every 0.25 seconds, read the battery and update F.
        // Not every loop, because sending new PIDF numbers to the hub is slow
        // and would make driving laggy. The battery changes slowly, so 0.25 s is plenty.
        if (voltageTimer.seconds() > 0.25) {
            updateLauncherPIDF();
            voltageTimer.reset();
        }

        // 2. Reset pose with X (field corner).
        if (gamepad1.x) {
            follower.setPose(poseFactory.of(139.043402778, 8.35243055556, 180));
        }

        boolean a = gamepad1.a;
        if(a && !lastA) running = !running;
        lastA = a;

        if (running) {
            intake.setPower(1);
            transfer.setPower(0.5);
        } else {
            intake.setPower(0);
            transfer.setPower(0);
        }

        if (gamepad1.right_trigger > 0.5) {
            transfer.setPower(1);
            intake.setPower(1);
            gateServo.setPosition(0.9);
        } else {
            gateServo.setPosition(0.62);
        }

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

        // NEW: one click of gamepad2 A starts auto align. A second click cancels it.
        // "a2 && !lastA2" means A was just pressed this loop, so holding A doesn't flip it on and off.
        boolean a2 = gamepad2.a;
        if (a2 && !lastA2) aligning = !aligning;
        lastA2 = a2;

        // NEW: the Limelight has found the goal only if BOTH are true:
        //   1. It sees a valid target.
        //   2. The result came from the pipeline we want (3 when y > 70.75, 2 when y <= 70.75).
        // Check 2 matters because right after a pipeline switch, the Limelight
        // can still send an old result from the other pipeline for a moment.
        boolean goalFound = llResult != null
                && llResult.isValid()
                && llResult.getPipelineIndex() == currentPipeline;

        // 5. Drive.
        if (aligning) {
            if (goalFound) {
                // NEW: found it. Stop all wheels and end auto align,
                // so the robot doesn't move once it sees the goal.
                mecanumDrive(0, 0, 0);
                aligning = false;
            } else {
                // NEW: not found yet. Turn in place (no driving forward or sideways).
                mecanumDrive(0, 0, ALIGN_TURN_SPEED);
            }
        } else {
            // Normal driving, same as before.
            mecanumDrive(gamepad2.left_stick_y, -gamepad2.left_stick_x, -gamepad2.right_stick_x);
        }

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
        telemetry.addData("Battery Volts", "%.2f", batteryVoltage.getVoltage()); // NEW: watch the battery sag
        telemetry.addData("Corrected F", "%.2f", correctedF);                    // NEW: the F actually being used
        telemetry.addData("Aligning", aligning);                                 // NEW: true while searching for the goal
        telemetry.addData("Goal Found", goalFound);                              // NEW: true when the right pipeline sees the goal
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Pipeline", currentPipeline);
        telemetry.update();
    }

    // NEW: voltage correction.
    // A low battery makes the motor weaker, so we make F bigger to make up for it.
    // Formula: F x 12 / battery volts.
    // Example: at 12 V, F stays 13.5. At 11 V, F becomes 13.5 x 12 / 11 = about 14.7.
    private void updateLauncherPIDF() {
        double volts = batteryVoltage.getVoltage();
        if (volts < 8) volts = 12; // NEW: ignore a bad reading (like 0) so F doesn't jump way up
        correctedF = F * 12 / volts;
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, correctedF));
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
        return (8.0108 * distance) + 740;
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

    void launch() {
        // The ONLY place the launcher velocity gets set each loop.
        if (gamepad1.right_bumper) {
            launcher.setVelocity(DEFAULT_LAUNCHER_VELOCITY);
        } else {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        }
    }
}