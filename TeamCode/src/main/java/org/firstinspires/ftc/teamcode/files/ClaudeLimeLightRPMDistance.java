package org.firstinspires.ftc.teamcode.files;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Claude LimeLight Plot Point", group = "StarterBot")
public class ClaudeLimeLightRPMDistance extends OpMode {


    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private DcMotor transfer = null;
    private Servo rightRampServo = null;
    private Servo leftRampServo = null;
    private Servo gateServo = null;


    private double P = 36.0;
    private double I = 0.0;
    private double D = 0.0;
    private double F = 12.5;


    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    // Create a variable to set to the intake.

    public int LAUNCHER_VELOCITY = 1220; //2678 RPM

    private Limelight3A limelight3A;

    // Height of the camera LENS from the floor (15.5 in).
    private double CAMERA_HEIGHT_CM = 39.37;

    // Camera mounting angle in degrees (up is positive).
    // Use the calibration below to find the right value, then type it in here.
    private double CAMERA_ANGLE = 41;

    // Height of the CENTER of the target from the floor (51 in).
    private double GOAL_Height = 129.54;

    // CALIBRATION: put the robot exactly this far from the target
    // (measured with a tape, camera lens to target), then press A on gamepad 1.
    private static final double KNOWN_DISTANCE_IN = 53.0;

    private double distance = 0;

    @Override
    public void init() {
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.pipelineSwitch(0);
        leftFrontDrive = hardwareMap.get(DcMotor.class, "lf");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rf");
        leftBackDrive = hardwareMap.get(DcMotor.class, "lb");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rb");
        intake = hardwareMap.get(DcMotor.class, "i");
        launcher = hardwareMap.get(DcMotorEx.class, "l");
        transfer = hardwareMap.get(DcMotor.class, "t");
        rightRampServo = hardwareMap.get(Servo.class, "rr");
        leftRampServo = hardwareMap.get(Servo.class, "lr");
        gateServo = hardwareMap.get(Servo.class, "gs");

        // making it so that the drive train motors all brake and don't coast to stop.

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, I, D, F));
    }

    @Override
    public void init_loop() {
    }

    public void start() {
        limelight3A.start();
    }


    @Override
    public void loop() {
        // Read the button every loop so the "was pressed" check stays accurate.
        boolean calibratePressed = gamepad1.aWasPressed();

        LLResult llResult = limelight3A.getLatestResult();

        if (llResult != null && llResult.isValid()) {
            double ty = llResult.getTy();

            if (calibratePressed) {
                CAMERA_ANGLE = calibrateCameraAngle(ty);
            }

            distance = getDistance(ty);
            telemetry.addData("ty (deg)", "%.2f", ty);
            telemetry.addData("Distance (cm)", "%.1f", distance);
            telemetry.addData("Distance (in)", "%.1f", distance / 2.54);
        } else {
            telemetry.addData("No Valid Target", "Found");
        }

        telemetry.addData("Camera Angle (deg)", "%.2f", CAMERA_ANGLE);
        telemetry.addData("Calibrate", "Place robot %.0f in away, press A", KNOWN_DISTANCE_IN);

        if (gamepad1.right_trigger > 0.5) {
            transfer.setPower(1);
            intake.setPower(1);
            gateServo.setPosition(0.4);
        } else {
            transfer.setPower(0);
            intake.setPower(0);
            gateServo.setPosition(0.62);
        }




        launch();

        /*
         * Show motor powers on the Driver Station via telemetry.
         */
        telemetry.addData("Front", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        telemetry.addData("Back", "left (%.2f), right (%.2f)", leftBackPower, rightBackPower);
        telemetry.addData("Triggers", "l. (%.2f), right (%.2f)", gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("Launcher RPM = ", "%5f", launcher.getVelocity() / 28 * 60);
        telemetry.addData("Launcher Velocity = ", "%5f", launcher.getVelocity());
        telemetry.update();
    }

    // Returns distance in centimeters (same unit as the heights).
    public double getDistance(double ty) {
        double angleToTarget = CAMERA_ANGLE + ty;
        double heightDifference = GOAL_Height - CAMERA_HEIGHT_CM;

        // An angle of 0 or less would give a negative or infinite distance.
        if (angleToTarget <= 0.5) {
            return Double.NaN;
        }

        return heightDifference / Math.tan(Math.toRadians(angleToTarget));
    }

    // Works out the real camera angle from a known, tape-measured distance.
    public double calibrateCameraAngle(double ty) {
        double heightDifference = GOAL_Height - CAMERA_HEIGHT_CM;
        double knownDistanceCm = KNOWN_DISTANCE_IN * 2.54;
        double trueAngleToTarget = Math.toDegrees(Math.atan(heightDifference / knownDistanceCm));
        return trueAngleToTarget - ty;
    }

    void launch() {
        /*
         * Calling gamepad1.right_bumper returns a boolean which will be true if the bumper is
         * held down, and false if it is not. Notably, this will continue to be true for every
         * cycle of our code that the driver holds down that bumper.
         * The first step of our launch() function is checking to see if the user is currently
         * holding down the right gamepad. If they are, then we want to start spinning up the launcher.
         * Otherwise, we start spinning the launcher down.
         */
        if (gamepad1.right_bumper) {
            launcher.setVelocity(LAUNCHER_VELOCITY);
        } else {
            launcher.setVelocity(0);
        }

        if (gamepad1.dpadDownWasPressed()) {
            LAUNCHER_VELOCITY -= 50;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            LAUNCHER_VELOCITY -= 10;
        }

        if (gamepad1.dpadUpWasPressed()) {
            LAUNCHER_VELOCITY += 50;
        }

        if (gamepad1.dpadRightWasPressed()) {
            LAUNCHER_VELOCITY += 10;
        }
    }
}