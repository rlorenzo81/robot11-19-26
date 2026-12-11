
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.turrettracking.TurretZeroStorage;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robotsystems.Flywheel2;
import org.firstinspires.ftc.teamcode.robotsystems.Intake;
import org.firstinspires.ftc.teamcode.robotsystems.MecanumDriveV4;
import org.firstinspires.ftc.teamcode.robotsystems.Pollinator;

@Disabled
@TeleOp(name = "TeleopV2TurretControl")
public class TeleopV2TurretControl extends OpMode {

    // Subsystems
    MecanumDriveV4 drive = new MecanumDriveV4();
    Flywheel2 fly = new Flywheel2();
    Intake intake = new Intake();
    Pollinator pollinate = new Pollinator();

    // ====================================
    // TURRET POSITION HOLD AND MANUAL JOG
    // ====================================

    // The turret holds its encoder position using the motor controller's
    // RUN_TO_POSITION mode. No Pinpoint or Limelight is required.
    private DcMotorEx turret;
    private int turretCenterTicks;
    private double turretTargetTicks;
    private boolean turretManualEnabled = false;
    private boolean turretJogWasActive = false;
    private long lastTurretUpdateNs;

    // All limits are relative to the original forward-facing encoder zero.
    // These are the same travel limits used by TurretTrackerV4.
    private static final int TURRET_LIMIT_TICKS = 350;

    // Rate of manual movement while GP1 D-pad is held, in ticks per second.
    private static final double TURRET_JOG_TICKS_PER_SECOND = 145.0;

    // RUN_TO_POSITION maximum motor power, INCLUDING while holding.
    // Reduce this if the turret hunts; increase slightly if it cannot hold.
    private static final double TURRET_HOLD_POWER = 0.25;

    // Update telemetry approximately 5 times per second
    private long lastMonitorTime = 0;
    private static final long MONITOR_INTERVAL_NS = 200_000_000L;

    @Override
    public void init() {

        // Pass telemetry to MecanumDrive3
        drive.init(hardwareMap, telemetry);

        fly.init(hardwareMap);
        intake.init(hardwareMap);
        pollinate.init(hardwareMap);

        // Initialize turret WITHOUT resetting its motor encoder.
        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setPower(0);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // After autonomous, reuse its original center reference. For
        // stand-alone testing without autonomous, physically center the
        // turret before INIT (the current encoder reading becomes zero).
        if (TurretZeroStorage.hasSavedZero()) {
            turretCenterTicks = TurretZeroStorage.getSavedZero();
        } else {
            turretCenterTicks = turret.getCurrentPosition();
        }

        turretTargetTicks = turret.getCurrentPosition();
        turret.setTargetPosition((int) Math.round(turretTargetTicks));
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(0); // Do not move until START.
        turretManualEnabled = false;
        turretJogWasActive = false;
        lastTurretUpdateNs = System.nanoTime();

        telemetry.addData("Turret zero source", TurretZeroStorage.hasSavedZero()
                ? "SAVED AUTONOMOUS" : "CURRENT POSITION (CENTER FIRST)");
        telemetry.addData("Turret relative ticks",
                turret.getCurrentPosition() - turretCenterTicks);
        telemetry.addLine("GP1 LEFT BUMPER toggles turret jog controls");
        telemetry.addLine("When enabled: GP1 DPAD LEFT / RIGHT moves turret");
        telemetry.addLine("Release DPAD: turret holds its last position");
        telemetry.update();
    }

    @Override
    public void loop() {

        // ====================================
        // DRIVETRAIN
        // ====================================

        drive.moveBot(
                gamepad1.left_stick_x,
                gamepad1.left_stick_y,
                gamepad1.right_stick_x
        );

        // ====================================
        // POLLINATOR
        // ====================================

        if (gamepad1.a) {
            pollinate.pollinatorDown();
        }
        else if (gamepad1.y) {
            pollinate.pollinatorUp();
        }

        // ====================================
        // FLYWHEEL RPM SELECTION
        // ====================================

        if (gamepad2.dpad_up) {
            fly.setTargetRPM(2325);
        }
        else if (gamepad2.dpad_down) {
            fly.setTargetRPM(2500);
        }
        else if (gamepad2.y) {
            fly.setTargetRPM(0);
        }

        // ====================================
        // INTAKE CONTROLS
        // ====================================

        if (gamepad2.a) {
            intake.intakeShoot();
        }
        else if (gamepad2.b) {
            intake.intakeDontShoot();
        }
        else if (gamepad2.left_bumper) {
            intake.stop();
        }
        else if (gamepad2.right_bumper) {
            intake.outtake();
        }

        // ====================================
        // TURRET MANUAL CONTROL + POSITION HOLD
        // ====================================

        // Left bumper toggles whether the D-pad can move the turret.
        // Even when controls are disabled, the turret stays at its target.
        if (gamepad1.leftBumperWasPressed()) {
            turretManualEnabled = !turretManualEnabled;
            turretJogWasActive = false;
            turretTargetTicks = turret.getCurrentPosition();
        }

        long turretNowNs = System.nanoTime();
        double turretDt = Math.min(0.05,
                Math.max(0.0, (turretNowNs - lastTurretUpdateNs) / 1.0e9));
        lastTurretUpdateNs = turretNowNs;

        int jogDirection = 0;
        if (turretManualEnabled) {
            // Positive encoder ticks turn LEFT, as in your V4 tracker.
            if (gamepad1.dpad_left && !gamepad1.dpad_right) jogDirection = 1;
            else if (gamepad1.dpad_right && !gamepad1.dpad_left) jogDirection = -1;
        }

        if (jogDirection != 0) {
            turretTargetTicks += jogDirection * TURRET_JOG_TICKS_PER_SECOND * turretDt;
            turretJogWasActive = true;
        } else if (turretJogWasActive) {
            // When the D-pad is released, hold the encoder position the
            // turret actually reached, rather than continue toward a jog target.
            turretTargetTicks = turret.getCurrentPosition();
            turretJogWasActive = false;
        }

        // Protect the same +/-350 tick range used in your V4 tracker.
        turretTargetTicks = Math.max(turretCenterTicks - TURRET_LIMIT_TICKS,
                Math.min(turretCenterTicks + TURRET_LIMIT_TICKS, turretTargetTicks));

        turret.setTargetPosition((int) Math.round(turretTargetTicks));
        turret.setPower(TURRET_HOLD_POWER);

        // ====================================
        // TELEMETRY
        // ====================================

        long now = System.nanoTime();

        if (now - lastMonitorTime >= MONITOR_INTERVAL_NS) {

            lastMonitorTime = now;

            // Read current for each motor
            double lfCurrent = drive.getLFCurrent();
            double lbCurrent = drive.getLBCurrent();
            double rfCurrent = drive.getRFCurrent();
            double rbCurrent = drive.getRBCurrent();

            double totalCurrent =
                    lfCurrent + lbCurrent
                    + rfCurrent + rbCurrent;

            double batteryVoltage = drive.getBatteryVoltage();

            telemetry.addLine("=== DRIVETRAIN ===");

            telemetry.addData(
                    "Battery Voltage",
                    "%.2f V",
                    batteryVoltage
            );

            telemetry.addData(
                    "Filtered Voltage",
                    "%.2f V",
                    drive.getFilteredVoltage()
            );

            telemetry.addData(
                    "LF Current",
                    "%.2f A",
                    lfCurrent
            );

            telemetry.addData(
                    "LB Current",
                    "%.2f A",
                    lbCurrent
            );

            telemetry.addData(
                    "RF Current",
                    "%.2f A",
                    rfCurrent
            );

            telemetry.addData(
                    "RB Current",
                    "%.2f A",
                    rbCurrent
            );

            telemetry.addData(
                    "Total Drive Current",
                    "%.2f A",
                    totalCurrent
            );

            telemetry.addData(
                    "Acceleration Multiplier",
                    "%.1fx",
                    drive.getVoltageMultiplier()
            );

            if (batteryVoltage < 10.5) {
                telemetry.addLine(
                        "WARNING: LOW BATTERY VOLTAGE"
                );
            }

            // ====================================
            // FLYWHEEL TELEMETRY
            // ====================================

            double targetRPM = fly.getTargetRPM();
            double actualRPM = fly.getRPM();
            double rpmError = targetRPM - actualRPM;

            telemetry.addLine("=== FLYWHEEL ===");

            telemetry.addData(
                    "Target RPM",
                    "%.0f",
                    targetRPM
            );

            telemetry.addData(
                    "Actual RPM",
                    "%.0f",
                    actualRPM
            );

            telemetry.addData(
                    "RPM Error",
                    "%.0f",
                    rpmError
            );

            telemetry.addData(
                    "Shooter Ready",
                    fly.atSpeed()
            );

            // ====================================
            // TURRET TELEMETRY
            // ====================================
            telemetry.addLine("=== TURRET HOLD ===");
            telemetry.addData("D-pad turret control",
                    turretManualEnabled ? "ENABLED" : "DISABLED (HOLDING)");
            telemetry.addData("Turret relative ticks",
                    turret.getCurrentPosition() - turretCenterTicks);
            telemetry.addData("Turret target relative ticks",
                    turret.getTargetPosition() - turretCenterTicks);
            telemetry.addData("Turret position error (ticks)",
                    turret.getTargetPosition() - turret.getCurrentPosition());
            telemetry.addData("Turret hold power", "%.2f", TURRET_HOLD_POWER);

            telemetry.update();
        }
    }

    @Override
    public void stop() {

        drive.stop();
        fly.stopMotors();
        intake.stop();
        if (turret != null) {
            turret.setPower(0);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }
}
