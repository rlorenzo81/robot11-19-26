package org.firstinspires.ftc.teamcode.turrettracking;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Turret Encoder Test", group = "Testing")
public class TurretEncoderTest extends OpMode {
    private static final int MAX_TICKS = 350;
    private static final double MAX_POWER = 0.20;
    private static final double CURRENT_TPD = 385.0 / 90.0;

    private DcMotorEx turret;
    private int centerTicks;
    private int measuredDegrees = 60;
    private boolean lastUp, lastDown, lastLeft, lastRight, lastA;
    private double positiveTPD = Double.NaN, negativeTPD = Double.NaN;
    private int positiveTicks, negativeTicks;
    private int positiveDegrees, negativeDegrees;

    @Override
    public void init() {
        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setPower(0);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        centerTicks = turret.getCurrentPosition();
        telemetry.addLine("Turret must be physically straight at INIT.");
        telemetry.addData("Center encoder", centerTicks);
        telemetry.update();
    }

    @Override
    public void loop() {
        int ticks = turret.getCurrentPosition() - centerTicks;
        double stick = gamepad1.left_stick_x;
        double power = Math.abs(stick) < 0.08 ? 0 : stick * MAX_POWER;
        // Same sign convention as TurretTrackerV4: positive power
        // must increase encoder ticks. Verify with a tiny movement.
        if ((ticks >= MAX_TICKS && power > 0)
                || (ticks <= -MAX_TICKS && power < 0)) {
            power = 0;
        }
        turret.setPower(power);

        if (gamepad1.dpad_up && !lastUp) measuredDegrees++;
        if (gamepad1.dpad_down && !lastDown) measuredDegrees--;
        if (gamepad1.dpad_right && !lastRight) measuredDegrees += 5;
        if (gamepad1.dpad_left && !lastLeft) measuredDegrees -= 5;
        measuredDegrees = Range.clip(measuredDegrees, 1, 80);

        double sample = Math.abs(ticks) / (double) measuredDegrees;
        if (gamepad1.a && !lastA && Math.abs(stick) < 0.08
                && Math.abs(ticks) > 0) {
            if (ticks > 0) {
                positiveTPD = sample;
                positiveTicks = ticks;
                positiveDegrees = measuredDegrees;
            } else {
                negativeTPD = sample;
                negativeTicks = ticks;
                negativeDegrees = measuredDegrees;
            }
        }
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastA = gamepad1.a;

        telemetry.addLine("Stick: rotate | D-pad: measured angle | A: save");
        telemetry.addData("Raw encoder", turret.getCurrentPosition());
        telemetry.addData("Relative ticks", ticks);
        telemetry.addData("Current calculated angle", "%.2f deg", ticks / CURRENT_TPD);
        telemetry.addData("Measured physical angle", "%d deg (magnitude)", measuredDegrees);
        telemetry.addData("Live ticks/degree", "%.4f", sample);
        telemetry.addData("Motor power", "%.2f", power);
        telemetry.addData("At encoder limit", Math.abs(ticks) >= MAX_TICKS);
        if (Double.isFinite(positiveTPD))
            telemetry.addData("Positive sample", "%d ticks / %d deg = %.4f",
                    positiveTicks, positiveDegrees, positiveTPD);
        if (Double.isFinite(negativeTPD))
            telemetry.addData("Negative sample", "%d ticks / %d deg = %.4f",
                    negativeTicks, negativeDegrees, negativeTPD);
        if (Double.isFinite(positiveTPD) && Double.isFinite(negativeTPD)) {
            double average = (positiveTPD + negativeTPD) / 2.0;
            telemetry.addData("Average ticks/degree", "%.4f", average);
            telemetry.addData("Direction difference", "%.4f",
                    Math.abs(positiveTPD - negativeTPD));
            telemetry.addData("Change vs current", "%.2f%%",
                    100.0 * (average / CURRENT_TPD - 1.0));
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (turret != null) turret.setPower(0);
    }
}
