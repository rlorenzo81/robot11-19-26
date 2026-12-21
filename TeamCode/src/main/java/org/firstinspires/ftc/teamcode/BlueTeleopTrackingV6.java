package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.AutoPoseStorage;
import org.firstinspires.ftc.teamcode.robotsystems.Flywheel2;
import org.firstinspires.ftc.teamcode.robotsystems.Intake;
import org.firstinspires.ftc.teamcode.robotsystems.MecanumDriveV4;
import org.firstinspires.ftc.teamcode.robotsystems.Pollinator;
import org.firstinspires.ftc.teamcode.turrettracking.TurretTrackerV6Blue;
import org.firstinspires.ftc.teamcode.turrettracking.TurretZeroStorage;

@TeleOp(name = "Blue Teleop Tracking V6")
public class BlueTeleopTrackingV6 extends OpMode {

    private final MecanumDriveV4 drive = new MecanumDriveV4();
    private final Pollinator pollinator = new Pollinator();
    private final Intake intake = new Intake();
    private final Flywheel2 fly = new Flywheel2();
    private final TurretTrackerV6Blue turret = new TurretTrackerV6Blue();

    private boolean turretReady = false;
    private Pose startingPose;
    private boolean manualMode = false;

    // false = use the measured autonomous ending pose and saved turret zero.
    // true = use the manual test position and establish a fresh turret zero.
    private static final boolean USE_TEST_POSE = false;
    private static final double TEST_START_X = 86.375;
    private static final double TEST_START_Y = 136.125;
    private static final double TEST_START_HEADING_DEG = 270;

    // Manual control when the autonomous pose or encoder zero is missing.
    // Preserve the existing fallback manual power; V6 tracking uses its own manual power.
    private static final double FALLBACK_MANUAL_POWER = 0.18;
    private static final int TURRET_LIMIT_TICKS = 350;

    private DcMotorEx fallbackTurretMotor;
    private int fallbackCenterTicks;
    private boolean fallbackUsesSavedZero;

    // Active manual hold, separate from automatic turret gains.
    // Start conservatively; adjust if the turret hunts or sags.
    private static final double MANUAL_HOLD_KP = 0.012;
    private static final double MANUAL_HOLD_MAX_POWER = 0.20;
    private static final int MANUAL_HOLD_DEADBAND_TICKS = 2;

    private DcMotorEx holdMotor;
    private int holdCenterTicks;
    private int holdTargetTicks;
    private boolean manualWasMoving = false;
    private double holdPower = 0.0;

    // Called when manual mode begins or when a D-pad movement ends.
    private void captureHoldPosition() {
        if (holdMotor != null) {
            holdTargetTicks = Range.clip(holdMotor.getCurrentPosition(),
                    holdCenterTicks - 350, holdCenterTicks + 350);
        }
        manualWasMoving = false;
    }

    // Hold the last manually selected position using encoder feedback.
    // Never command movement farther outward at either software limit.
    private void applyManualHold() {
        if (holdMotor == null) return;

        int current = holdMotor.getCurrentPosition();
        int error = holdTargetTicks - current;
        double power = 0.0;

        if (Math.abs(error) > MANUAL_HOLD_DEADBAND_TICKS) {
            power = Range.clip(error * MANUAL_HOLD_KP,
                    -MANUAL_HOLD_MAX_POWER, MANUAL_HOLD_MAX_POWER);
        }

        int relative = current - holdCenterTicks;
        if ((relative >= 350 && power > 0)
                || (relative <= -350 && power < 0)) {
            power = 0.0;
        }

        holdPower = power;
        holdMotor.setPower(power);
    }

    @Override
    public void init() {
        drive.init(hardwareMap);
        fly.init(hardwareMap);
        intake.init(hardwareMap);
        pollinator.init(hardwareMap);
        turretReady = false;

        if (USE_TEST_POSE) {
            startingPose = new Pose(
                    TEST_START_X, TEST_START_Y,
                    Math.toRadians(TEST_START_HEADING_DEG));
        } else {
            startingPose = AutoPoseStorage.getPose();
        }

        boolean validPose = startingPose != null
                && Double.isFinite(startingPose.x())
                && Double.isFinite(startingPose.y())
                && Double.isFinite(startingPose.heading());

        boolean validZero = USE_TEST_POSE || TurretZeroStorage.hasSavedZero();

        if (validPose && validZero) {
            // Manual test: turret must be physically forward at INIT.
            // Autonomous: restore saved zero even if turret is rotated.
            turret.init(hardwareMap, startingPose, !USE_TEST_POSE);
            turretReady = true;
            turret.selectAudienceCell();
        } else {
            // No pose or saved zero: DO NOT initialize automatic tracking.
            // Initialize only the turret motor so manual control still works.
            fallbackTurretMotor = hardwareMap.get(DcMotorEx.class, "turret");
            fallbackTurretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            fallbackTurretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            fallbackTurretMotor.setPower(0);

            // Use the true saved center if available. Without it, the turret
            // MUST be physically centered before INIT for limits to be valid.
            fallbackUsesSavedZero = TurretZeroStorage.hasSavedZero();
            fallbackCenterTicks = fallbackUsesSavedZero
                    ? TurretZeroStorage.getSavedZero()
                    : fallbackTurretMotor.getCurrentPosition();

            manualMode = true;
        }

        // Share the motor with the tracker, without creating a second tracker.
        holdMotor = hardwareMap.get(DcMotorEx.class, "turret");
        holdCenterTicks = turretReady ? turret.getCenterEncoderTicks() : fallbackCenterTicks;
        captureHoldPosition();

        telemetry.addData("Pose source", USE_TEST_POSE ? "MANUAL TEST" : "AUTONOMOUS");
        telemetry.addData("Starting pose loaded", validPose);
        telemetry.addData("Turret zero source", USE_TEST_POSE ? "NEW TEST ZERO" :
                (TurretZeroStorage.hasSavedZero() ? "AUTONOMOUS ZERO" : "NOT AVAILABLE"));
        if (turretReady) {
            telemetry.addData("Start X", "%.2f", startingPose.x());
            telemetry.addData("Start Y", "%.2f", startingPose.y());
            telemetry.addData("Start heading", "%.1f", Math.toDegrees(startingPose.heading()));
            telemetry.addData("Turret center encoder", turret.getCenterEncoderTicks());
            telemetry.addData("Turret raw encoder", turret.getRawEncoderTicks());
            telemetry.addData("Turret relative ticks", turret.getTurretTicks());
        } else {
            telemetry.addLine("NO VALID AUTO POSE/ZERO - MANUAL TURRET AVAILABLE");
            if (!fallbackUsesSavedZero) {
                telemetry.addLine("WARNING: turret must be physically centered at INIT");
            }
        }
        telemetry.addLine("GP1 LEFT BUMPER = Manual / Auto (if pose available)");
        telemetry.addLine("MANUAL: GP1 DPAD LEFT / RIGHT = Turret");
        telemetry.addLine("Release D-Pad = ACTIVE ENCODER HOLD");
        telemetry.addLine("GP1 X / B = Blue Audience / Far");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Preserve your existing drive controls.
        drive.moveBot(gamepad1.left_stick_x, gamepad1.left_stick_y,
                gamepad1.right_stick_x);

        // Pollinator, unchanged.
        if (gamepad1.a) pollinator.pollinatorDown();
        else if (gamepad1.y) pollinator.pollinatorUp();

        // Flywheel, unchanged.
        if (gamepad2.dpad_up) fly.setTargetRPM(2450);
        else if (gamepad2.dpad_down) fly.setTargetRPM(2500);
        else if (gamepad2.y) fly.setTargetRPM(0);

        // Intake, unchanged.
        if (gamepad2.a) intake.intakeShoot();
        else if (gamepad2.b) intake.intakeDontShoot();
        else if (gamepad2.left_bumper) intake.stop();
        else if (gamepad2.right_bumper) intake.outtake();

        // A press toggles manual/automatic when auto tracking is available.
        // If there is no pose/zero, manual control ALWAYS remains available.
        if (gamepad1.leftBumperWasPressed()) {
            if (turretReady) {
                manualMode = !manualMode;
                turret.setManualMode(manualMode);
                manualMode = turret.getMode() == TurretTrackerV6Blue.Mode.MANUAL;
                if (manualMode) captureHoldPosition();
            } else {
                manualMode = true;
            }
        }

        // Continuous D-pad values: keep rotating while held.
        double manualCommand = 0.0;
        if (gamepad1.dpad_left && !gamepad1.dpad_right) manualCommand = 1.0;
        else if (gamepad1.dpad_right && !gamepad1.dpad_left) manualCommand = -1.0;

        if (turretReady) {
            if (gamepad1.xWasPressed()) turret.selectAudienceCell();
            if (gamepad1.bWasPressed()) turret.selectFarCell();

            // Existing tracker enforces +/-350 tick limits in manual mode.
            turret.update(manualMode ? manualCommand : 0.0);
            if (manualMode) {
                if (manualCommand != 0.0) {
                    manualWasMoving = true;
                    holdTargetTicks = holdMotor.getCurrentPosition();
                    holdPower = 0.0;
                } else {
                    if (manualWasMoving) captureHoldPosition();
                    applyManualHold();
                }
            }
        } else {
            // Direct manual mode; never attempts Pinpoint/Limelight tracking.
            // Retain the same encoder travel limits as the normal tracker.
            int relativeTicks = fallbackTurretMotor.getCurrentPosition() - fallbackCenterTicks;
            double power = manualCommand * FALLBACK_MANUAL_POWER;
            if ((relativeTicks >= TURRET_LIMIT_TICKS && power > 0)
                    || (relativeTicks <= -TURRET_LIMIT_TICKS && power < 0)) {
                power = 0;
            }
            if (manualCommand != 0.0) {
                fallbackTurretMotor.setPower(power);
                manualWasMoving = true;
                holdTargetTicks = fallbackTurretMotor.getCurrentPosition();
                holdPower = 0.0;
            } else {
                if (manualWasMoving) captureHoldPosition();
                applyManualHold();
            }
        }

        telemetry.addLine("===== BLUE V6 TURRET =====");
        telemetry.addData("Mode", turretReady ? turret.getMode() : "MANUAL ONLY - NO POSE/ZERO");
        telemetry.addData("Automatic tracking available", turretReady);

        if (turretReady) {
            telemetry.addData("CELL", turret.getSelectedCell());
            if (manualMode) {
                telemetry.addData("Hold target ticks", holdTargetTicks - holdCenterTicks);
                telemetry.addData("Manual hold power", "%.3f", holdPower);
            }
            telemetry.addData("Robot XY", "%.1f / %.1f", turret.getRobotX(), turret.getRobotY());
            telemetry.addData("Heading", "%.1f", turret.getRobotHeadingDegrees());
            telemetry.addData("Target XY", "%.1f / %.1f", turret.getTargetX(), turret.getTargetY());
            telemetry.addData("Desired / Actual", "%.1f / %.1f",
                    turret.getDesiredTurretAngle(), turret.getActualTurretAngle());
            telemetry.addData("Error", "%.2f", turret.getAngleError());
            telemetry.addData("Turret ticks", turret.getTurretTicks());
            telemetry.addData("Motor power", "%.3f", turret.getMotorPower());
            telemetry.addData("Reachable", turret.isTargetReachable());
            telemetry.addData("At limit", turret.isAtLimit());
            telemetry.addLine("===== VISION =====");
            telemetry.addData("Camera configured", turret.isCameraAvailable());
            telemetry.addData("Vision correction enabled", TurretTrackerV6Blue.ENABLE_VISION_CORRECTION);
            telemetry.addData("Matched selected Blue tags", turret.hasMatchedTags());
            telemetry.addData("Camera center tx", "%.2f", turret.getCameraTx());
            telemetry.addData("Vision bias", "%.2f", turret.getVisionBiasDeg());
            telemetry.addLine("===== STATUS =====");
            telemetry.addData("Odometry fault", turret.isPoseFault());
            if (turret.isPoseFault()) telemetry.addData("Fault", turret.getFaultReason());
            telemetry.addData("kP / kFF", "%.5f / %.6f", turret.getkP(), turret.getkFF());
        } else {
            int ticks = fallbackTurretMotor.getCurrentPosition() - fallbackCenterTicks;
            telemetry.addData("Turret relative ticks", ticks);
            telemetry.addData("At limit", Math.abs(ticks) >= TURRET_LIMIT_TICKS);
            telemetry.addData("Motor power", "%.3f", fallbackTurretMotor.getPower());
            telemetry.addData("Hold target ticks", holdTargetTicks - holdCenterTicks);
            telemetry.addData("Manual hold power", "%.3f", holdPower);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.moveBot(0, 0, 0);
        if (turretReady) turret.stop();
        if (fallbackTurretMotor != null) fallbackTurretMotor.setPower(0);
    }
}
