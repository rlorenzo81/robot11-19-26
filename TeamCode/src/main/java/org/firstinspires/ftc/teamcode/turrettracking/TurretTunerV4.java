package org.firstinspires.ftc.teamcode.turrettracking;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.AutoPoseStorage;
import org.firstinspires.ftc.teamcode.robotsystems.Flywheel2;
import org.firstinspires.ftc.teamcode.robotsystems.Intake;
import org.firstinspires.ftc.teamcode.robotsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.robotsystems.Pollinator;

@TeleOp(name = "Turret Tuner V4 - Hybrid Red")
public class TurretTunerV4 extends OpMode {
    private final MecanumDrive drive = new MecanumDrive();
    private final Pollinator pollinator = new Pollinator();
    private final Intake intake = new Intake();
    private final Flywheel2 fly = new Flywheel2();
    private final TurretTrackerV4 turret = new TurretTrackerV4();

    private boolean turretReady = false;
    private Pose startingPose;
    private boolean manualMode = false;

    // TEST-ONLY fallback for when you are NOT running autonomous first.
    // Leave false in competitions; never guess where the robot starts.
    private static final boolean USE_KNOWN_TEST_START = false;
    private static final double TEST_START_X = 57;
    private static final double TEST_START_Y = 9.6004;
    private static final double TEST_START_HEADING_DEG = 90;

    private final double[] stepSizes = {0.1, 0.01, 0.001, 0.0001, 0.00001, 0.000001, 0.0000001};
    private int stepIndex = 2;
    private static final double FF_STEP = 0.0001;

    @Override
    public void init() {
        drive.init(hardwareMap);
        fly.init(hardwareMap);
        intake.init(hardwareMap);
        pollinator.init(hardwareMap);
        turretReady = false;

        startingPose = AutoPoseStorage.getPose();
        if (startingPose == null && USE_KNOWN_TEST_START) {
            startingPose = new Pose(TEST_START_X, TEST_START_Y,
                    Math.toRadians(TEST_START_HEADING_DEG));
        }

        if (startingPose != null
                && Double.isFinite(startingPose.x())
                && Double.isFinite(startingPose.y())
                && Double.isFinite(startingPose.heading())) {
            // PHYSICALLY POINT TURRET FORWARD BEFORE PRESSING INIT.
            turret.init(hardwareMap, startingPose);
            turretReady = true;
            turret.selectAudienceCell();
        }
        telemetry.addData("Auto pose loaded", turretReady);
        if (turretReady) {
            telemetry.addData("Start X", "%.2f", startingPose.x());
            telemetry.addData("Start Y", "%.2f", startingPose.y());
            telemetry.addData("Start heading", "%.1f", Math.toDegrees(startingPose.heading()));
        } else {
            telemetry.addLine("NO VALID AUTO POSE: TURRET DISABLED");
        }
        telemetry.addLine("GP1 X / B = Audience / Far");
        telemetry.addLine("GP1 BACK = Manual / Auto turret");
        telemetry.addLine("MANUAL: GP2 right stick X moves turret");
        telemetry.addLine("GP2 X = change kP step size");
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
        if (gamepad2.dpad_up) fly.setTargetRPM(2325);
        else if (gamepad2.dpad_down) fly.setTargetRPM(2500);
        else if (gamepad2.y) fly.setTargetRPM(0);

        // Intake, unchanged.
        if (gamepad2.a) intake.intakeShoot();
        else if (gamepad2.b) intake.intakeDontShoot();
        else if (gamepad2.left_bumper) intake.stop();
        else if (gamepad2.right_bumper) intake.outtake();

        if (!turretReady) {
            telemetry.addLine("TURRET DISABLED - NO STARTING POSE");
            telemetry.update();
            return;
        }

        if (gamepad1.xWasPressed()) turret.selectAudienceCell();
        if (gamepad1.bWasPressed()) turret.selectFarCell();

        // Manual override requires one deliberate BACK press.
        // If Pinpoint has faulted, it will NOT re-enter automatic mode.
        if (gamepad1.backWasPressed()) {
            manualMode = !manualMode;
            turret.setManualMode(manualMode);
            manualMode = turret.getMode() == TurretTrackerV4.Mode.MANUAL;
        }

        if (gamepad2.xWasPressed()) stepIndex = (stepIndex + 1) % stepSizes.length;
        if (gamepad1.dpadLeftWasPressed()) turret.setkP(turret.getkP() - stepSizes[stepIndex]);
        if (gamepad1.dpadRightWasPressed()) turret.setkP(turret.getkP() + stepSizes[stepIndex]);
        if (gamepad1.rightBumperWasPressed()) turret.setkFF(turret.getkFF() + FF_STEP);
        if (gamepad1.leftBumperWasPressed()) turret.setkFF(turret.getkFF() - FF_STEP);

        // In manual mode, right stick X directly drives turret at LOW power.
        // Keep it away from hard stops during initial test.
        turret.update(gamepad2.right_stick_x);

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
        telemetry.addData("Matched 35+36", turret.hasMatchedTags());
        telemetry.addData("Camera center tx", "%.2f", turret.getCameraTx());
        telemetry.addData("Vision bias", "%.2f", turret.getVisionBiasDeg());
        telemetry.addLine("===== SAFETY =====");
        telemetry.addData("Odometry fault", turret.isPoseFault());
        if (turret.isPoseFault()) telemetry.addData("Fault", turret.getFaultReason());
        telemetry.addData("kP / kFF", "%.5f / %.6f", turret.getkP(), turret.getkFF());
        telemetry.addData("kP step (GP2 X)", "%.7f", stepSizes[stepIndex]);
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.moveBot(0, 0, 0);
        if (turretReady) turret.stop();
    }
}
