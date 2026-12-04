package org.firstinspires.ftc.teamcode.not_using_teleops;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * Ramp Servo Tuner
 *
 * Controls (gamepad1):
 *   D-pad Up / Down     -> LEFT ramp servo  +/- 0.01
 *   Y / A               -> RIGHT ramp servo +/- 0.01
 *   Hold Right Bumper   -> fine steps of 0.001 instead of 0.01
 *   X                   -> set BOTH servos to the left servo's value
 *   B                   -> reset BOTH servos to 0.30
 *
 * Telemetry shows each servo's position. Nudge each side until the bar is
 * level, then copy the two numbers into your TeleOp.
 *
 * NOTE: Change the hardwareMap names below to match your robot config.
 */
//@TeleOp(name = "Ramp Servo Tuner", group = "StarterBot")
public class RampServoTuner extends LinearOpMode {

    @Override
    public void runOpMode() {
        Servo leftRampServo  = hardwareMap.get(Servo.class, "lr");
        Servo rightRampServo = hardwareMap.get(Servo.class, "rr");

        double leftPos  = 0.50;
        double rightPos = 0.50;

        // Previous button states, so one press = one step
        boolean prevUp = false, prevDown = false, prevY = false, prevA = false;
        boolean prevX = false, prevB = false;

        telemetry.addLine("Ready. Press START to move servos to 0.30.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double step = gamepad1.right_bumper ? 0.001 : 0.01;

            // Left servo: D-pad
            if (gamepad1.dpad_up && !prevUp)     leftPos += step;
            if (gamepad1.dpad_down && !prevDown) leftPos -= step;

            // Right servo: Y / A
            if (gamepad1.y && !prevY) rightPos += step;
            if (gamepad1.a && !prevA) rightPos -= step;

            // Match both to left value
            if (gamepad1.x && !prevX) rightPos = leftPos;

            // Reset both
            if (gamepad1.b && !prevB) {
                leftPos = 0.30;
                rightPos = 0.30;
            }

            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;
            prevY = gamepad1.y;
            prevA = gamepad1.a;
            prevX = gamepad1.x;
            prevB = gamepad1.b;

            // Keep values in the legal 0..1 range
            leftPos  = Math.max(0.0, Math.min(1.0, leftPos));
            rightPos = Math.max(0.0, Math.min(1.0, rightPos));

            leftRampServo.setPosition(leftPos);
            rightRampServo.setPosition(rightPos);

            telemetry.addData("LEFT  ramp (Dpad Up/Down)", "%.3f", leftPos);
            telemetry.addData("RIGHT ramp (Y/A)",          "%.3f", rightPos);
            telemetry.addData("Difference (R - L)",        "%.3f", rightPos - leftPos);
            telemetry.addData("Step size", step == 0.01 ? "0.01 (hold RB for 0.001)" : "0.001 (fine)");
            telemetry.update();
        }
    }
}