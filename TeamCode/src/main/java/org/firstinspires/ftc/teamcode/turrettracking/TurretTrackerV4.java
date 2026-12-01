package org.firstinspires.ftc.teamcode.turrettracking;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// New experimental tracker. Leave TurretTrackerV3 unchanged.
// Uses Pedro/Pinpoint for primary field aiming and optional Limelight correction.
public class TurretTrackerV4 {

    // COPY THESE SIX NUMBERS FROM YOUR WORKING TurretTrackerV3.
    // Distances in Pedro field INCHES, not millimeters.
    private static final double RED_AUDIENCE_X = Double.NaN;
    private static final double RED_AUDIENCE_Y = Double.NaN;
    private static final double RED_FAR_X = Double.NaN;
    private static final double RED_FAR_Y = Double.NaN;
    private static final double TURRET_FORWARD = Double.NaN;
    private static final double TURRET_LEFT = Double.NaN;

    // Camera correction starts OFF. Verify camera angle/sign on blocks first.
    // Camera must face straight ahead along the turret's zero direction.
    // We only trust matched central tags 35+36 on the RED AUDIENCE CELL.
    // Red Far vision correction is intentionally disabled until its geometry is verified.
    public static boolean ENABLE_VISION_CORRECTION = false;
    private static final String LIMELIGHT_NAME = "limelight"; // Change if needed.
    private static final int RED_PIPELINE = 1;
    private static final long MAX_FRAME_AGE_MS = 150;
    private static final double MAX_ACCEPTED_TX_DEG = 12.0;
    private static final double MAX_VISION_BIAS_DEG = 8.0;
    private static final double VISION_GAIN_PER_NEW_FRAME = 0.12;
    private static final double MAX_PAIR_DISAGREEMENT_DEG = 10.0;

    // Preserve V3's mechanical limits and starting gains.
    private static final int MAX_TURRET_TICKS = 350;
    private static final double TICKS_PER_DEGREE = 385.0 / 90.0;
    private static final double MAX_POWER = 0.60;
    private static final double MOTOR_SIGN = 1.0; // Same convention as V3.
    private static final double POSITION_TOLERANCE_DEG = 0.5;
    private static final double MANUAL_POWER = 0.18;
    private static final double MAX_POSE_JUMP_IN = 24.0;
    private static final double MAX_HEADING_JUMP_DEG = 75.0;

    private double kP = 0.04;
    private double kFF = -0.003;

    public enum RedCell { AUDIENCE, FAR }
    public enum Mode { AUTOMATIC, MANUAL }

    private RedCell selectedCell = RedCell.AUDIENCE;
    private Mode mode = Mode.AUTOMATIC;
    private DcMotorEx motor;
    private PinpointLocalizer localizer;
    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;
    private boolean cameraAvailable = false;
    private boolean ready = false;
    private boolean poseFault = false;
    private String faultReason = "";

    private int centerTicks;
    private double targetX, targetY;
    private double robotX, robotY, headingDeg;
    private double lastX, lastY, lastHeadingDeg;
    private boolean havePreviousPose = false;
    private double desiredDeg, actualDeg, angleError, yawRate, motorPower;
    private double visionBiasDeg = 0.0;
    private double cameraTx = Double.NaN;
    private boolean matchedTags = false;
    private long lastCameraTimestamp = Long.MIN_VALUE;
    private boolean reachable = false;

    public void init(HardwareMap hardwareMap, Pose startingPose) {
        motor = hardwareMap.get(DcMotorEx.class, "turret");
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);

        // Turret MUST physically face forward when INIT is pressed.
        centerTicks = motor.getCurrentPosition();
        if (startingPose == null || !finite(startingPose.x(), startingPose.y(), startingPose.heading())) {
            fault("No valid starting pose");
            return;
        }

        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "Pinpoint");
        localizer.setPose(startingPose);
        selectAudienceCell();

        // Vision is optional: a disconnected Limelight does not stop manual mode
        // or the Pinpoint-only test, but telemetry will report it missing.
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(RED_PIPELINE);
            limelight.start();
            cameraAvailable = true;
        } catch (RuntimeException ex) {
            cameraAvailable = false;
            limelight = null;
        }
        ready = true;
    }

    public void selectAudienceCell() { selectCell(RedCell.AUDIENCE, RED_AUDIENCE_X, RED_AUDIENCE_Y); }
    public void selectFarCell() { selectCell(RedCell.FAR, RED_FAR_X, RED_FAR_Y); }
    private void selectCell(RedCell cell, double x, double y) {
        selectedCell = cell;
        targetX = x;
        targetY = y;
        visionBiasDeg = 0;
        lastCameraTimestamp = Long.MIN_VALUE;
    }

    public void setManualMode(boolean manual) {
        if (!manual && poseFault) return; // Never auto-recover from an odometry fault.
        mode = manual ? Mode.MANUAL : Mode.AUTOMATIC;
        motorPower = 0;
        if (motor != null) motor.setPower(0);
    }

    // manualStick: -1 to +1, controls turret only in manual mode.
    public void update(double manualStick) {
        if (!ready || motor == null) return;
        actualDeg = getTurretTicks() / TICKS_PER_DEGREE;
        matchedTags = false;
        cameraTx = Double.NaN;

        if (mode == Mode.MANUAL) {
            // Manual turret is allowed even when odometry is unreliable.
            setSafePower(Range.clip(manualStick, -1, 1) * MANUAL_POWER);
            return;
        }

        if (poseFault) { stopMotor(); return; }
        try {
            localizer.update();
            Pose pose = localizer.pose();
            if (pose == null || !finite(pose.x(), pose.y(), pose.heading())) {
                fault("Invalid Pinpoint pose"); return;
            }
            if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
                fault("Pinpoint status: " + pinpoint.getDeviceStatus()); return;
            }
            robotX = pose.x();
            robotY = pose.y();
            headingDeg = Math.toDegrees(pose.heading());
            yawRate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
            if (!Double.isFinite(yawRate)) { fault("Invalid yaw rate"); return; }

            if (havePreviousPose) {
                double delta = Math.hypot(robotX - lastX, robotY - lastY);
                double headingJump = Math.abs(wrap(headingDeg - lastHeadingDeg));
                if (delta > MAX_POSE_JUMP_IN || headingJump > MAX_HEADING_JUMP_DEG) {
                    fault("Implausible position/heading jump"); return;
                }
            }
            lastX = robotX;
            lastY = robotY;
            lastHeadingDeg = headingDeg;
            havePreviousPose = true;

            if (!finite(targetX, targetY, TURRET_FORWARD, TURRET_LEFT)) {
                fault("Enter all V4 target/turret offsets"); return;
            }

            double h = pose.heading();
            double turretX = robotX + TURRET_FORWARD * Math.cos(h) - TURRET_LEFT * Math.sin(h);
            double turretY = robotY + TURRET_FORWARD * Math.sin(h) + TURRET_LEFT * Math.cos(h);
            double baseAngle = wrap(Math.toDegrees(Math.atan2(targetY - turretY, targetX - turretX) - h));

            // Only a NEW, recent frame from the correct CELL may alter our aim.
            readVisionCorrection();
            desiredDeg = wrap(baseAngle + visionBiasDeg);
            reachable = Math.abs(desiredDeg * TICKS_PER_DEGREE) <= MAX_TURRET_TICKS;
            if (!reachable) { stopMotor(); return; }

            angleError = wrap(desiredDeg - actualDeg);
            double output = (Math.abs(angleError) < POSITION_TOLERANCE_DEG ? 0 : kP * angleError)
                    + kFF * yawRate;
            setSafePower(Range.clip(output * MOTOR_SIGN, -MAX_POWER, MAX_POWER));
        } catch (RuntimeException ex) {
            fault("Pinpoint/tracker exception: " + ex.getClass().getSimpleName());
        }
    }

    private void readVisionCorrection() {
        // WARNING: only audience center pair geometry was checked.
        if (!cameraAvailable || limelight == null || selectedCell != RedCell.AUDIENCE) return;
        try {
            LLResult result = limelight.getLatestResult();
            if (result == null || !result.isValid() || result.getStaleness() > MAX_FRAME_AGE_MS) return;
            long timestamp = result.getControlHubTimeStamp();
            if (timestamp <= lastCameraTimestamp) return;
            lastCameraTimestamp = timestamp;

            double tx35 = Double.NaN;
            double tx36 = Double.NaN;
            for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
                if (f.getFiducialId() == 35) tx35 = f.getTargetXDegrees();
                if (f.getFiducialId() == 36) tx36 = f.getTargetXDegrees();
            }
            if (!finite(tx35, tx36)) return;
            if (Math.abs(tx35 - tx36) > MAX_PAIR_DISAGREEMENT_DEG) return;
            cameraTx = (tx35 + tx36) / 2.0;
            matchedTags = true;
            if (!ENABLE_VISION_CORRECTION || Math.abs(cameraTx) > MAX_ACCEPTED_TX_DEG) return;

            // Limelight tx is positive to camera right. Our positive turret
            // encoder angle is LEFT, so subtract tx to move toward the target.
            // Keep an accumulated, capped correction rather than changing
            // robot pose. This must be sign-tested before enabling!
            visionBiasDeg = Range.clip(
                    visionBiasDeg - VISION_GAIN_PER_NEW_FRAME * cameraTx,
                    -MAX_VISION_BIAS_DEG, MAX_VISION_BIAS_DEG);
        } catch (RuntimeException ex) {
            // Bad camera data must never crash primary tracking.
            matchedTags = false;
        }
    }

    private void setSafePower(double requested) {
        int ticks = getTurretTicks();
        // Positive motor power must produce POSITIVE encoder ticks.
        // Verify carefully during the first slow bench test.
        if ((ticks >= MAX_TURRET_TICKS && requested > 0)
                || (ticks <= -MAX_TURRET_TICKS && requested < 0)) {
            requested = 0;
        }
        motorPower = requested;
        motor.setPower(requested);
    }

    private void fault(String reason) {
        poseFault = true;
        faultReason = reason;
        stopMotor();
    }

    private void stopMotor() {
        motorPower = 0;
        if (motor != null) motor.setPower(0);
    }

    public void stop() {
        stopMotor();
        if (limelight != null) limelight.stop();
    }

    private static boolean finite(double... values) {
        for (double d : values) if (!Double.isFinite(d)) return false;
        return true;
    }
    private static double wrap(double a) {
        while (a > 180) a -= 360;
        while (a < -180) a += 360;
        return a;
    }

    public void setkP(double value) { kP = Range.clip(value, 0, 0.2); }
    public void setkFF(double value) { kFF = Range.clip(value, -0.02, 0.02); }
    public double getkP() { return kP; }
    public double getkFF() { return kFF; }
    public int getTurretTicks() { return motor == null ? 0 : motor.getCurrentPosition() - centerTicks; }
    public double getRobotX() { return robotX; }
    public double getRobotY() { return robotY; }
    public double getRobotHeadingDegrees() { return headingDeg; }
    public double getYawRate() { return yawRate; }
    public double getDesiredTurretAngle() { return desiredDeg; }
    public double getActualTurretAngle() { return actualDeg; }
    public double getAngleError() { return angleError; }
    public double getMotorPower() { return motorPower; }
    public double getTargetX() { return targetX; }
    public double getTargetY() { return targetY; }
    public RedCell getSelectedCell() { return selectedCell; }
    public Mode getMode() { return mode; }
    public boolean isPoseValid() { return ready && !poseFault; }
    public boolean isPoseFault() { return poseFault; }
    public String getFaultReason() { return faultReason; }
    public boolean isTargetReachable() { return reachable; }
    public boolean isAtLimit() { return Math.abs(getTurretTicks()) >= MAX_TURRET_TICKS; }
    public boolean isCameraAvailable() { return cameraAvailable; }
    public boolean hasMatchedTags() { return matchedTags; }
    public double getCameraTx() { return cameraTx; }
    public double getVisionBiasDeg() { return visionBiasDeg; }
}
