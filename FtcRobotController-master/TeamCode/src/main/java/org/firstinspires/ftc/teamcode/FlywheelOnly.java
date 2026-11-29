package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.mechanisms.FeederLauncher;

/**
 * Runs ONLY the flywheel ("launcher" motor). Nothing else moves.
 *
 * Gamepad2:
 *   A            = start the flywheel
 *   B            = stop the flywheel
 *   D-pad UP     = +25 RPM
 *   D-pad DOWN   = -25 RPM
 *
 * Telemetry: target RPM, actual RPM, and whether it's at speed.
 */
@TeleOp(name = "Flywheel Only", group = "Test")
public class FlywheelOnly extends OpMode {

    private static final double TICKS_PER_REV = 28.0;   // flywheel motor encoder (same as the teleop)
    private static final double START_RPM     = 2400;   // target when the OpMode starts
    private static final double STEP_RPM      = 25;     // D-pad up/down step
    private static final double MAX_RPM       = 6000;
    private static final double AT_SPEED_RPM  = 50;     // "at speed" = within this of the target

    private DcMotorEx flywheel = null;
    private double targetRpm = START_RPM;
    private boolean running = false;
    private boolean lastUp = false, lastDown = false;

    @Override
    public void init() {
        try {
            flywheel = hardwareMap.get(DcMotorEx.class, "launcher");
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // coast down
            flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel.setDirection(FeederLauncher.FLYWHEEL_DIRECTION);   // set once in FeederLauncher
            telemetry.addLine("Flywheel ready. Gamepad2: A = start, B = stop, D-pad up/down = +/-25 RPM.");
        } catch (Exception e) {
            flywheel = null;
            telemetry.addLine("⚠️ No motor named \"launcher\" in the robot configuration.");
        }
    }

    @Override
    public void loop() {
        if (flywheel == null) {
            telemetry.addLine("⚠️ No motor named \"launcher\" in the robot configuration.");
            telemetry.update();
            return;
        }

        // Start / stop
        if (gamepad2.a) running = true;
        if (gamepad2.b) running = false;

        // +/- 25 RPM, once per press
        boolean up = gamepad2.dpad_up, down = gamepad2.dpad_down;
        if (up && !lastUp)     targetRpm = Math.min(MAX_RPM, targetRpm + STEP_RPM);
        if (down && !lastDown) targetRpm = Math.max(0, targetRpm - STEP_RPM);
        lastUp = up;
        lastDown = down;

        if (running) {
            flywheel.setVelocity(targetRpm * TICKS_PER_REV / 60.0);   // ticks per second
        } else {
            flywheel.setPower(0);
        }

        double rpm = flywheel.getVelocity() * 60.0 / TICKS_PER_REV;
        boolean atSpeed = running && Math.abs(rpm - targetRpm) <= AT_SPEED_RPM;
        telemetry.addData("Flywheel", running ? (atSpeed ? "AT SPEED" : "spinning up...") : "stopped (A = start)");
        telemetry.addData("Target", "%.0f RPM", targetRpm);
        telemetry.addData("Actual", "%.0f RPM", rpm);
        telemetry.addLine("Gamepad2: A start | B stop | D-pad up/down +/-25 RPM");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (flywheel != null) flywheel.setPower(0);
    }
}
