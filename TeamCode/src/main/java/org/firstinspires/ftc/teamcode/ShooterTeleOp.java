package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.Arrays;

/**
 * TeleOp: mecanum drive + goBILDA Pinpoint odometry + shooter RPM looked up
 * from a table of tuned field positions (x, y -> RPM).
 *
 * HOW IT WORKS
 *   You fill RPM_TABLE with spots on the field and the RPM that works from each.
 *   At runtime the code reads your (x, y) and blends the RPMs of the nearest
 *   tuned spots (closer spot = more influence). Standing exactly on a tuned
 *   spot gives exactly that spot's RPM.
 *
 * CONTROLS (gamepad1)
 *   Left stick       - drive
 *   Right stick X    - turn
 *   Right trigger    - spin up shooter
 *   A                - re-localize (reset pose to START pose below)
 *
 *   TUNING MODE
 *   X                - toggle tuning mode on/off
 *   D-pad up/down    - tuning RPM +/- 50
 *   D-pad right/left - tuning RPM +/- 10
 *   B                - log "{ x, y, rpm }" row to telemetry log. Copy it into RPM_TABLE.
 *
 * HARDWARE NAMES
 *   leftFront, rightFront, leftBack, rightBack, shooter, odo
 */
@TeleOp(name = "TeleOp Shooter Table", group = "Main")
public class ShooterTeleOp extends LinearOpMode {

    // =============== YOUR TUNED TABLE: { x (in), y (in), rpm } ===============
    // These are PLACEHOLDERS. Use tuning mode to find real values, then replace them.
    private static final double[][] RPM_TABLE = {
            { 72,  8.1, 2501 },
            { 72.3,  17.7, 2655},
            { 97.5,  12.7, 2761 },
            { 71.9 ,  7.9, 2851 },
            { 17.0, -33.6, 2701 },
            { 9.8, -39.1, 2951 },
            { -10.7, -55.8, 3311 },
    };

    // How many nearest table points get blended together
    private static final int POINTS_TO_BLEND = 3;

    // =============== MOTOR ===============
    // Encoder ticks per shooter motor revolution (at the encoder, after any gearing
    // that's between the motor and the encoder). goBILDA 5202/5203 bare motor = 28.
    // CHECK YOUR MOTOR'S SPEC SHEET.
    private static final double SHOOTER_TICKS_PER_REV = 28;

    // How close (RPM) the shooter must be to the target to count as "ready"
    private static final double RPM_TOLERANCE = 100;

    // =============== START POSE (inches, degrees) ===============
    // Where the robot is when you init / press A. Your table coordinates use this frame.
    // Simplest: always start from the same spot and keep these numbers the same.
    private static final double START_X = 72;
    private static final double START_Y = 8;
    private static final double START_HEADING_DEG = 90;

    // =============== PINPOINT POD OFFSETS (mm) ===============
    // From the robot's center of rotation to each pod's wheel contact line.
    // X pod: left of center = positive.  Y pod: forward of center = positive.
    private static final double POD_X_OFFSET_MM = -84.0;  // MEASURE YOURS
    private static final double POD_Y_OFFSET_MM = -168.0; // MEASURE YOURS

    private GoBildaPinpointDriver odo;
    private DcMotorEx shooter;
    private DcMotor leftFront, rightFront, leftBack, rightBack;

    @Override
    public void runOpMode() {
        // ---------- Drive motors ----------
        leftFront = hardwareMap.get(DcMotor.class, "lf");
        rightFront = hardwareMap.get(DcMotor.class, "rf");
        leftBack = hardwareMap.get(DcMotor.class, "lb");
        rightBack = hardwareMap.get(DcMotor.class, "rb");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{leftFront, rightFront, leftBack, rightBack}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // ---------- Shooter ----------
        shooter = hardwareMap.get(DcMotorEx.class, "l");
        shooter.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // shooter.setDirection(DcMotorSimple.Direction.REVERSE); // uncomment if it spins backwards

        // ---------- Pinpoint ----------
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        odo.setOffsets(POD_X_OFFSET_MM, POD_Y_OFFSET_MM, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // Flip to REVERSED if the pose moves the wrong way when you push the robot by hand.
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);

        telemetry.addLine("Calibrating Pinpoint IMU - keep robot STILL");
        telemetry.update();
        odo.resetPosAndIMU();
        sleep(300);
        setStartPose();

        telemetry.addLine("Ready. Press START.");
        telemetry.update();
        waitForStart();

        boolean lastA = false, lastX = false, lastB = false;
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;

        boolean tuningMode = false;
        double tuningRpm = 3000;

        while (opModeIsActive()) {
            odo.update(); // once per loop

            // ---------- Pose ----------
            Pose2D pose = odo.getPosition();
            double x = pose.getX(DistanceUnit.INCH);
            double y = pose.getY(DistanceUnit.INCH);
            double headingDeg = pose.getHeading(AngleUnit.DEGREES);

            // ---------- Buttons (edge detection) ----------
            boolean a = gamepad1.a, xBtn = gamepad1.x, b = gamepad1.b;
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;

            if (a && !lastA) setStartPose();

            double tableRpm = getRpmForPosition(x, y);

            if (xBtn && !lastX) {
                tuningMode = !tuningMode;
                if (tuningMode) tuningRpm = tableRpm > 0 ? tableRpm : tuningRpm; // start from table value
            }
            if (tuningMode) {
                if (up && !lastUp) tuningRpm += 50;
                if (down && !lastDown) tuningRpm -= 50;
                if (right && !lastRight) tuningRpm += 10;
                if (left && !lastLeft) tuningRpm -= 10;
                tuningRpm = Math.max(0, tuningRpm);

                if (b && !lastB) {
                    telemetry.log().add(String.format("{ %.1f, %.1f, %.0f },", x, y, tuningRpm));
                }
            }

            lastA = a; lastX = xBtn; lastB = b;
            lastUp = up; lastDown = down; lastLeft = left; lastRight = right;

            // ---------- Target RPM ----------
            double targetRpm = tuningMode ? tuningRpm : tableRpm;

            // ---------- Shooter ----------
            boolean shooting = gamepad1.right_trigger > 0.1;
            if (shooting) {
                shooter.setVelocity(rpmToTicksPerSec(targetRpm));
            } else {
                shooter.setVelocity(0);
            }
            double actualRpm = ticksPerSecToRpm(shooter.getVelocity());
            boolean ready = shooting && Math.abs(actualRpm - targetRpm) < RPM_TOLERANCE;

            // ---------- Mecanum drive ----------
            double fwd = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x * 1.1;
            double turn = gamepad1.right_stick_x;
            double denom = Math.max(Math.abs(fwd) + Math.abs(strafe) + Math.abs(turn), 1.0);
            leftFront.setPower((fwd + strafe + turn) / denom);
            leftBack.setPower((fwd - strafe + turn) / denom);
            rightFront.setPower((fwd - strafe - turn) / denom);
            rightBack.setPower((fwd + strafe - turn) / denom);

            // ---------- Telemetry ----------
            telemetry.addData("Mode", tuningMode ? "TUNING (X to exit, B to log point)" : "AUTO (table)");
            telemetry.addData("Pinpoint status", odo.getDeviceStatus());
            telemetry.addData("Pose", "X %.1f  Y %.1f  H %.1f deg", x, y, headingDeg);
            telemetry.addData("Table RPM here", "%.0f", tableRpm);
            telemetry.addData("Target RPM", "%.0f", targetRpm);
            telemetry.addData("Actual RPM", "%.0f", actualRpm);
            telemetry.addData("Shooter ready", ready);
            telemetry.update();
        }

        shooter.setVelocity(0);
        leftFront.setPower(0); rightFront.setPower(0);
        leftBack.setPower(0); rightBack.setPower(0);
    }

    private void setStartPose() {
        odo.setPosition(new Pose2D(DistanceUnit.INCH, START_X, START_Y,
                AngleUnit.DEGREES, START_HEADING_DEG));
    }

    /**
     * Looks up the RPM for a field position by blending the nearest tuned points
     * (inverse-distance weighting). Returns 0 if the table is empty.
     */
    private double getRpmForPosition(double x, double y) {
        int n = RPM_TABLE.length;
        if (n == 0) return 0;

        // Distance from current position to each table point
        final double[] dist = new double[n];
        Integer[] order = new Integer[n];
        for (int i = 0; i < n; i++) {
            dist[i] = Math.hypot(x - RPM_TABLE[i][0], y - RPM_TABLE[i][1]);
            order[i] = i;
        }
        Arrays.sort(order, (p, q) -> Double.compare(dist[p], dist[q]));

        // Standing basically on a tuned point -> use it exactly
        if (dist[order[0]] < 0.5) return RPM_TABLE[order[0]][2];

        int k = Math.min(POINTS_TO_BLEND, n);
        double weightSum = 0, rpmSum = 0;
        for (int i = 0; i < k; i++) {
            int idx = order[i];
            double w = 1.0 / (dist[idx] * dist[idx]);
            weightSum += w;
            rpmSum += w * RPM_TABLE[idx][2];
        }
        return rpmSum / weightSum;
    }

    private double rpmToTicksPerSec(double rpm) {
        return rpm * SHOOTER_TICKS_PER_REV / 60.0;
    }

    private double ticksPerSecToRpm(double ticksPerSec) {
        return ticksPerSec * 60.0 / SHOOTER_TICKS_PER_REV;
    }
}