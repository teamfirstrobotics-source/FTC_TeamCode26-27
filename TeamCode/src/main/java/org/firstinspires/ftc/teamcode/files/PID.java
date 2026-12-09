package org.firstinspires.ftc.teamcode.files; // <-- change to match the folder this file is in

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/*
 * Shooter tuner using only the plain FTC SDK (no Ivy, no FTC Dashboard, no RobotConstants).
 *
 * Tune with the gamepad, then copy the "Save these" line from telemetry into your code.
 *
 * All hardware is set up directly in initHardware() below. Change the names there
 * if yours differ from your robot configuration.
 *
 * CONTROLS (gamepad1)
 *   D-pad L/R  pick parameter       D-pad U/D  change it
 *   RB / LB    step x10 / /10       X          flywheel on/off
 *   B          step test            Y          reset shot stats
 *   RT (hold)  shoot: intake + transfer ON, gate open
 *   BACK       undo all tuning changes
 */
@TeleOp(name = "PID Tuner", group = "TeleOp")
public class PID extends LinearOpMode {

    // ===================== FEED / GATE SETTINGS =====================
    private static final double INTAKE_POWER   = 1.0;
    private static final double TRANSFER_POWER = 1.0;
    private static final double GATE_OPEN      = 0.4;  // gate position while RT is held
    private static final double GATE_CLOSED    = 0.62;   // gate position when RT is released

    // ===================== STARTING VALUES (copy yours from RobotConstants) =====================
    private double flywheelP = 36.0;
    private double flywheelI = 0.0;
    private double flywheelD = 0.0;
    private double flywheelF = 12.5;
    private double flywheelVelocity = 1220;   // ticks per second
    private double hoodPosition = 0.5;
    private static final double READY_TOLERANCE = 40;   // ticks per second

    // ===================== TUNER SETTINGS =====================
    private static final double TRIGGER_THRESHOLD = 0.3;
    private static final double STEP_TEST_DELTA = 300;
    private static final long STEP_TEST_PERIOD_MS = 1500;
    private static final double SHOT_DROP_TPS = 40;
    private static final double MAX_VELOCITY = 1500;
    private static final double MIN_TUNE_VELOCITY = 150;

    private enum Param {P, D, F, VELOCITY, HOOD}

    private static final double[] BASE_STEP = {0.5, 0.1, 0.5, 25, 0.01};

    // ===================== HARDWARE =====================
    private DcMotorEx flywheel1;
    private DcMotor intake, transfer;
    private Servo gateServo;

    // ===================== STATE =====================
    private final Gamepad g1 = new Gamepad();
    private final Gamepad g1Prev = new Gamepad();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();

    private Param selected = Param.F;
    private final double[] stepScale = {1, 1, 1, 1, 1};
    private boolean flywheelOn = true;
    private boolean stepTest = false;
    private boolean stepHigh = true;
    private boolean wasReady = false;
    private boolean gateOpen = false;

    private double appliedP = Double.NaN, appliedI = Double.NaN, appliedD = Double.NaN, appliedF = Double.NaN;
    private double targetVelocity = 0;

    private boolean inDip = false;
    private double dipMin = 0;
    private double lastDrop = Double.NaN;
    private double lastRecoveryMs = Double.NaN;
    private int shots = 0;

    private double startP, startI, startD, startF, startVelocity, startHood;

    @Override
    public void runOpMode() {
        initHardware();

        if (flywheelVelocity < MIN_TUNE_VELOCITY) flywheelVelocity = 855;
        startP = flywheelP;
        startI = flywheelI;
        startD = flywheelD;
        startF = flywheelF;
        startVelocity = flywheelVelocity;
        startHood = hoodPosition;

        telemetry.addLine("ShooterTuner ready. Flywheel starts at PLAY.");
        telemetry.addLine("Hold RT to run intake + transfer and open the gate.");
        telemetry.addLine("Keep hands clear of the intake.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        stepTimer.reset();

        while (opModeIsActive()) {
            // Catching Exception works on both old SDKs (copy throws RobotCoreException)
            // and new SDKs (copy throws nothing).
            try {
                g1Prev.copy(g1);
                g1.copy(gamepad1);
            } catch (Exception ignored) {
            }

            buttons();
            applyGains();
            applyVelocity();
            feed();

            measureShots();
            readyRumble();
            addTelemetry();
        }

        // Stop everything when the OpMode ends
        flywheel1.setVelocity(0);
        intake.setPower(0);
        transfer.setPower(0);
    }

    // ===================== HARDWARE =====================

    private void initHardware() {
        // Names must match your robot configuration on the Driver Station
        flywheel1 = hardwareMap.get(DcMotorEx.class, "l");
        transfer = hardwareMap.get(DcMotor.class, "t");
        intake = hardwareMap.get(DcMotor.class, "i");
        gateServo = hardwareMap.get(Servo.class, "gs");

        flywheel1.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotorEx m : new DcMotorEx[]{flywheel1}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        intake.setPower(0);
        transfer.setPower(0);
    }

    // ===================== BUTTONS =====================

    private void buttons() {
        if (pressed(g1.dpad_right, g1Prev.dpad_right)) {
            selected = Param.values()[(selected.ordinal() + 1) % Param.values().length];
        }
        if (pressed(g1.dpad_left, g1Prev.dpad_left)) {
            int n = Param.values().length;
            selected = Param.values()[(selected.ordinal() + n - 1) % n];
        }
        if (pressed(g1.dpad_up, g1Prev.dpad_up)) change(+step());
        if (pressed(g1.dpad_down, g1Prev.dpad_down)) change(-step());
        if (pressed(g1.right_bumper, g1Prev.right_bumper)) {
            stepScale[selected.ordinal()] = Math.min(100, stepScale[selected.ordinal()] * 10);
        }
        if (pressed(g1.left_bumper, g1Prev.left_bumper)) {
            stepScale[selected.ordinal()] = Math.max(0.001, stepScale[selected.ordinal()] / 10);
        }
        if (pressed(g1.x, g1Prev.x)) {
            flywheelOn = !flywheelOn;
            gamepad1.rumbleBlips(flywheelOn ? 2 : 1);
        }
        if (pressed(g1.b, g1Prev.b)) {
            stepTest = !stepTest;
            stepHigh = true;
            stepTimer.reset();
            gamepad1.rumbleBlips(stepTest ? 2 : 1);
        }
        if (pressed(g1.y, g1Prev.y)) {
            lastDrop = Double.NaN;
            lastRecoveryMs = Double.NaN;
            shots = 0;
            gamepad1.rumbleBlips(1);
        }
        if (pressed(g1.back, g1Prev.back)) {
            flywheelP = startP;
            flywheelI = startI;
            flywheelD = startD;
            flywheelF = startF;
            flywheelVelocity = startVelocity;
            hoodPosition = startHood;
            gamepad1.rumble(300);
        }
    }

    private double step() {
        return BASE_STEP[selected.ordinal()] * stepScale[selected.ordinal()];
    }

    private void change(double delta) {
        switch (selected) {
            case P:
                flywheelP = round(Math.max(0, flywheelP + delta));
                break;
            case D:
                flywheelD = round(Math.max(0, flywheelD + delta));

                break;
            case F:
                flywheelF = round(Math.max(0, flywheelF + delta));
                break;
            case VELOCITY:
                flywheelVelocity = round(Math.max(MIN_TUNE_VELOCITY,
                        Math.min(MAX_VELOCITY, flywheelVelocity + delta)));
                break;
            case HOOD:
                hoodPosition = round(Math.max(0, Math.min(1, hoodPosition + delta)));
                break;
        }
    }

    private static double round(double v) {
        return Math.round(v * 10000.0) / 10000.0;
    }

    // ===================== SHOOTER =====================

    private void applyGains() {
        if (flywheelP != appliedP || flywheelI != appliedI
                || flywheelD != appliedD || flywheelF != appliedF) {
            PIDFCoefficients pidf = new PIDFCoefficients(flywheelP, flywheelI, flywheelD, flywheelF);
            flywheel1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

            appliedP = flywheelP;
            appliedI = flywheelI;
            appliedD = flywheelD;
            appliedF = flywheelF;
        }
    }

    private double commandedVelocity() {
        if (!flywheelOn) return 0;
        double base = Math.max(MIN_TUNE_VELOCITY, Math.min(MAX_VELOCITY, flywheelVelocity));
        if (stepTest) {
            if (stepTimer.milliseconds() >= STEP_TEST_PERIOD_MS) {
                stepHigh = !stepHigh;
                stepTimer.reset();
            }
            return stepHigh ? base : Math.max(MIN_TUNE_VELOCITY, base - STEP_TEST_DELTA);
        }
        return base;
    }

    private void applyVelocity() {
        double velocity = commandedVelocity();
        if (velocity != targetVelocity) {
            flywheel1.setVelocity(velocity);
            targetVelocity = velocity;
        }
    }

    private boolean flywheelIsOn() {
        return targetVelocity > 0;
    }

    // ===================== FEED =====================

    // Hold RT: intake + transfer at full power, gate open (0.62).
    // Release RT: intake + transfer stopped, gate closed (0.9).
    private void feed() {
        if (g1.right_trigger > TRIGGER_THRESHOLD) {
            intake.setPower(INTAKE_POWER);
            transfer.setPower(TRANSFER_POWER);
            gateServo.setPosition(GATE_OPEN);
            gateOpen = true;
        } else {
            intake.setPower(0);
            transfer.setPower(0);
            gateServo.setPosition(GATE_CLOSED);
            gateOpen = false;
        }
    }

    // ===================== SHOT MEASUREMENT =====================

    private void measureShots() {
        if (stepTest || !flywheelIsOn()) {
            inDip = false;
            return;
        }
        double v = flywheel1.getVelocity();
        if (!inDip) {
            if (gateOpen && v < targetVelocity - SHOT_DROP_TPS) {
                inDip = true;
                dipMin = v;
                shotTimer.reset();
            }
        } else {
            dipMin = Math.min(dipMin, v);
            if (Math.abs(v - targetVelocity) <= READY_TOLERANCE) {
                inDip = false;
                shots++;
                lastDrop = targetVelocity - dipMin;
                lastRecoveryMs = shotTimer.milliseconds();
            } else if (shotTimer.milliseconds() > 3000) {
                inDip = false;
            }
        }
    }

    private boolean flywheelReady() {
        return flywheelIsOn() && Math.abs(targetVelocity - flywheel1.getVelocity()) <= READY_TOLERANCE;
    }

    private void readyRumble() {
        boolean ready = flywheelReady();
        if (ready && !wasReady && !stepTest) gamepad1.rumbleBlips(2);
        wasReady = ready;
    }

    // ===================== TELEMETRY =====================

    private void addTelemetry() {
        double v = flywheel1.getVelocity();

        telemetry.addData("target", targetVelocity);
        telemetry.addData("velocity", v);
        telemetry.addData("error", targetVelocity - v);

        telemetry.addLine();
        telemetry.addData(">> Editing", "%s   (step %s)", selected, fmt(step()));
        telemetry.addData(mark(Param.P) + "P", fmt(flywheelP));
        telemetry.addData(mark(Param.D) + "D", fmt(flywheelD));
        telemetry.addData(mark(Param.F) + "F", fmt(flywheelF));
        telemetry.addData(mark(Param.VELOCITY) + "Velocity (tps)", fmt(flywheelVelocity));
        telemetry.addData(mark(Param.HOOD) + "Hood", fmt(hoodPosition));
        telemetry.addData("   I (fixed)", fmt(flywheelI));

        telemetry.addLine();
        telemetry.addData("Flywheel", !flywheelOn ? "OFF"
                : (stepTest ? "STEP TEST" : (flywheelReady() ? "READY" : "spinning up")));
        telemetry.addData("Gate", gateOpen ? "OPEN (0.62)" : "CLOSED (0.9)");
        telemetry.addData("Feed", gateOpen ? "intake + transfer ON" : "intake + transfer OFF");
        telemetry.addData("Shots measured", shots);
        telemetry.addData("Last shot drop (tps)",
                Double.isNaN(lastDrop) ? "-" : String.format(Locale.US, "%.0f", lastDrop));
        telemetry.addData("Last recovery (ms)",
                Double.isNaN(lastRecoveryMs) ? "-" : String.format(Locale.US, "%.0f", lastRecoveryMs));

        telemetry.addLine();
        telemetry.addLine("D-pad L/R pick | D-pad U/D change | RB/LB step x10 / /10");
        telemetry.addLine("X flywheel | B step test | hold RT shoot | Y reset shot stats | BACK undo all");
        telemetry.addLine(String.format(Locale.US,
                "Save these: P = %s; I = %s; D = %s; F = %s; VELOCITY = %s; HOOD = %s;",
                fmt(flywheelP), fmt(flywheelI), fmt(flywheelD), fmt(flywheelF),
                fmt(flywheelVelocity), fmt(hoodPosition)));
        telemetry.update();
    }

    private String mark(Param p) {
        return p == selected ? "> " : "   ";
    }

    private static String fmt(double v) {
        String s = String.format(Locale.US, "%.4f", v);
        s = s.replaceAll("0+$", "");
        return s.endsWith(".") ? s + "0" : s;
    }

    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }
}