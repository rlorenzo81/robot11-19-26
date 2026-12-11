package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.AutoPoseStorage;
import org.firstinspires.ftc.teamcode.robotsystems.Flywheel2;
import org.firstinspires.ftc.teamcode.robotsystems.Intake;
import org.firstinspires.ftc.teamcode.robotsystems.MecanumDriveV4;
import org.firstinspires.ftc.teamcode.robotsystems.Pollinator;
import org.firstinspires.ftc.teamcode.turrettracking.TurretTrackerV4;
import org.firstinspires.ftc.teamcode.turrettracking.TurretZeroStorage;

@Disabled
@TeleOp(name = "RedTeleop Tracking V4")
public class RedTeleopTrackingV4 extends OpMode {

    private final MecanumDriveV4 drive = new MecanumDriveV4();
    private final Pollinator pollinator = new Pollinator();
    private final Intake intake = new Intake();
    private final Flywheel2 fly = new Flywheel2();
    private final TurretTrackerV4 turret = new TurretTrackerV4();

    // True when the Pinpoint/Limelight tracker has a valid starting pose AND zero.
    private boolean turretReady = false;
    private Pose startingPose;
    private boolean manualMode = false;

    // Direct motor control is available even without a transferred robot pose.
    // It is used ONLY when the automatic tracker cannot be initialized.
    private DcMotorEx manualTurretMotor;
    private int manualCenterTicks = 0;
    private boolean manualMotorReady = false;
    private boolean manualZeroKnown = false;
    private double manualMotorPower = 0.0;

    // Match the original V4 tracker manual power and travel limit.
    // Change MANUAL_POWER here if you later change it in TurretTrackerV4.
    private static final double MANUAL_POWER = 0.18;
    private static final int MAX_TURRET_TICKS = 350;

    // false = use saved autonomous pose and saved turret zero.
    // true  = use manually entered pose, with turret physically centered at INIT.
    private static final boolean USE_TEST_POSE = false;

    private static final double TEST_START_X = 57;
    private static final double TEST_START_Y = 9.6004;
    private static final double TEST_START_HEADING_DEG = 90;

    @Override
    public void init() {
        drive.init(hardwareMap);
        fly.init(hardwareMap);
        intake.init(hardwareMap);
        pollinator.init(hardwareMap);

        turretReady = false;
        manualMotorReady = false;
        manualZeroKnown = false;
        manualMode = false;

        if (USE_TEST_POSE) {
            startingPose = new Pose(
                    TEST_START_X,
                    TEST_START_Y,
                    Math.toRadians(TEST_START_HEADING_DEG));
        } else {
            startingPose = AutoPoseStorage.getPose();
        }

        boolean validPose = startingPose != null
                && Double.isFinite(startingPose.x())
                && Double.isFinite(startingPose.y())
                && Double.isFinite(startingPose.heading());
        boolean haveTurretZero = USE_TEST_POSE || TurretZeroStorage.hasSavedZero();

        // Initialize the existing automatic tracker ONLY with a valid pose and zero.
        // Do not give the tracker guessed field coordinates.
        if (validPose && haveTurretZero) {
            turret.init(hardwareMap, startingPose, !USE_TEST_POSE);
            turret.selectAudienceCell();
            turretReady = true;
        } else {
            // Fallback: initialize the turret motor independently of Pinpoint.
            // No robot pose is needed to manually turn the turret.
            manualTurretMotor = hardwareMap.get(DcMotorEx.class, "turret");
            manualTurretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            manualTurretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            manualTurretMotor.setPower(0);
            manualMotorReady = true;

            // If autonomous saved a turret zero, use it even if pose is missing.
            // Otherwise, use current encoder ticks as a TEMPORARY reference.
            // When no saved zero exists, physically center the turret before INIT
            // to ensure the +/-350 tick protection corresponds to true center.
            if (!USE_TEST_POSE && TurretZeroStorage.hasSavedZero()) {
                manualCenterTicks = TurretZeroStorage.getSavedZero();
                manualZeroKnown = true;
            } else {
                manualCenterTicks = manualTurretMotor.getCurrentPosition();
                manualZeroKnown = false;
            }

            // Force manual mode: automatic aiming cannot operate without pose.
            manualMode = true;
        }

        telemetry.addData("Pose source", USE_TEST_POSE ? "MANUAL TEST" : "AUTONOMOUS");
        telemetry.addData("Valid starting pose", validPose);
        telemetry.addData("Saved turret zero", !USE_TEST_POSE && TurretZeroStorage.hasSavedZero());
        telemetry.addData("Automatic tracking available", turretReady);
        if (turretReady) {
            telemetry.addData("Start X", "%.2f", startingPose.x());
            telemetry.addData("Start Y", "%.2f", startingPose.y());
            telemetry.addData("Start heading", "%.1f", Math.toDegrees(startingPose.heading()));
            telemetry.addData("Turret center encoder", turret.getCenterEncoderTicks());
            telemetry.addData("Turret raw encoder", turret.getRawEncoderTicks());
            telemetry.addData("Turret relative ticks", turret.getTurretTicks());
        } else {
            telemetry.addLine("NO VALID POSE/ZERO: MANUAL TURRET AVAILABLE");
            if (!manualZeroKnown) {
                telemetry.addLine("WARNING: No saved zero; center turret BEFORE INIT");
            }
        }
        telemetry.addLine("GP1 LEFT BUMPER = Manual / Auto (if pose available)");
        telemetry.addLine("MANUAL: GP1 D-Pad LEFT / RIGHT = turret");
        telemetry.addLine("GP1 X / B = Audience / Far (automatic)");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Existing drivetrain controls.
        drive.moveBot(gamepad1.left_stick_x, gamepad1.left_stick_y,
                gamepad1.right_stick_x);

        // Pollinator, unchanged.
        if (gamepad1.a) pollinator.pollinatorDown();
        else if (gamepad1.y) pollinator.pollinatorUp();

        // Flywheel, unchanged.
        if (gamepad2.dpad_up) fly.setTargetRPM(2325);
        else if (gamepad2.dpad_down) fly.setTargetRPM(2500);
        else if (gamepad2.y) fly.setTargetRPM(0);

        // Intake, unchanged.
        if (gamepad2.a) intake.intakeShoot();
        else if (gamepad2.b) intake.intakeDontShoot();
        else if (gamepad2.left_bumper) intake.stop();
        else if (gamepad2.right_bumper) intake.outtake();

        // One press of GP1 left bumper toggles manual / automatic when possible.
        // Without a pose, remain in manual mode so the driver retains control.
        if (gamepad1.leftBumperWasPressed()) {
            if (turretReady) {
                manualMode = !manualMode;
                turret.setManualMode(manualMode);
                manualMode = turret.getMode() == TurretTrackerV4.Mode.MANUAL;
            } else {
                manualMode = true;
            }
        }

        // D-pad left = positive turret encoder ticks; right = negative ticks.
        // Continuous input while held. Releasing both stops commanded motion.
        double manualInput = 0.0;
        if (gamepad1.dpad_left && !gamepad1.dpad_right) {
            manualInput = 1.0;
        } else if (gamepad1.dpad_right && !gamepad1.dpad_left) {
            manualInput = -1.0;
        }

        if (turretReady) {
            // Target switching only affects automatic aiming; selection is stored
            // while manual mode is enabled and takes effect upon returning to auto.
            if (gamepad1.xWasPressed()) turret.selectAudienceCell();
            if (gamepad1.bWasPressed()) turret.selectFarCell();

            // Existing V4 controls motor power and encoder limits in both modes.
            turret.update(manualMode ? manualInput : 0.0);

            telemetry.addLine("===== V4 TRACKING =====");
            telemetry.addData("Mode", turret.getMode());
            telemetry.addData("CELL", turret.getSelectedCell());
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
            telemetry.addData("Vision correction enabled", TurretTrackerV4.ENABLE_VISION_CORRECTION);
            telemetry.addData("Matched selected Red tags", turret.hasMatchedTags());
            telemetry.addData("Camera center tx", "%.2f", turret.getCameraTx());
            telemetry.addData("Vision bias", "%.2f", turret.getVisionBiasDeg());
            telemetry.addLine("===== SAFETY =====");
            telemetry.addData("Odometry fault", turret.isPoseFault());
            if (turret.isPoseFault()) telemetry.addData("Fault", turret.getFaultReason());
            telemetry.addData("kP / kFF", "%.5f / %.6f", turret.getkP(), turret.getkFF());
        } else {
            // Independent manual fallback when autonomous pose transfer failed.
            // No calls to turret.update(), which requires a valid localizer.
            if (manualMotorReady) {
                int relativeTicks = manualTurretMotor.getCurrentPosition() - manualCenterTicks;
                double requested = manualInput * MANUAL_POWER;
                if ((relativeTicks >= MAX_TURRET_TICKS && requested > 0)
                        || (relativeTicks <= -MAX_TURRET_TICKS && requested < 0)) {
                    requested = 0;
                }
                manualTurretMotor.setPower(requested);
                manualMotorPower = requested;

                telemetry.addLine("===== MANUAL TURRET (NO POSE) =====");
                telemetry.addData("Mode", "MANUAL ONLY");
                telemetry.addData("Turret relative ticks", relativeTicks);
                telemetry.addData("Motor power", "%.3f", manualMotorPower);
                telemetry.addData("At limit", Math.abs(relativeTicks) >= MAX_TURRET_TICKS);
                telemetry.addData("Zero source", manualZeroKnown ? "SAVED AUTO ZERO" : "CURRENT TICKS AT INIT");
                if (!manualZeroKnown) {
                    telemetry.addLine("CAUTION: Verify forward turret zero and end stops");
                }
            } else {
                telemetry.addLine("TURRET MOTOR UNAVAILABLE");
            }
            telemetry.addLine("AUTOMATIC AIM DISABLED: NO VALID POSE/ZERO");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        drive.moveBot(0, 0, 0);
        if (turretReady) {
            turret.stop();
        } else if (manualTurretMotor != null) {
            manualTurretMotor.setPower(0);
        }
    }
}
