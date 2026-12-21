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

// V6 experimental tracker based on Blue V4. Keep the original Blue V4 unchanged.
// Uses Pedro/Pinpoint for primary field aiming and optional Limelight correction.
public class TurretTrackerV6Blue {

    // Enter measured BLUE CELL field coordinates below; leave as NaN until measured.
    // Distances in Pedro field INCHES, not millimeters.
    private static final double BLUE_AUDIENCE_X = 83.625;
    private static final double BLUE_AUDIENCE_Y = 51.50;

    // BLUE FAR CELL
    private static final double BLUE_FAR_X = 83.625;
    private static final double BLUE_FAR_Y = 91.875;
    // Turret offsets are identical because this is the same robot.
    private static final double TURRET_FORWARD =
            -0.5;

    private static final double TURRET_LEFT =
            0;

    // V6: experimental position-dependent correction (degrees per degree).
    // 0.00 = original V4 aim; +0.05 = aim farther toward the opposite side
    // of the CELL as the shooting position becomes more oblique.
    // Use a negative value if testing shows the correction goes the wrong way.
    // Adjust this one number in Android Studio; no tuner changes are required.
    private static final double APPROACH_CORRECTION = 0.05;

    // Vision correction enabled; verify camera angle/sign during testing.
    // Camera must face straight ahead along the turret's zero direction.
    // Blue Audience uses tags 38-41; Blue Far uses tags 42-45.
    // Any visible tag can estimate CELL center using assumed horizontal offsets; verify for blue.
    public static boolean ENABLE_VISION_CORRECTION = true; // Enable after verifying Blue offsets and camera sign.
    private static final String LIMELIGHT_NAME = "limelight"; // Change if needed.
    private static final int BLUE_PIPELINE = 2;
    private static final long MAX_FRAME_AGE_MS = 150;
    private static final double MAX_ACCEPTED_TX_DEG = 12.0;
    private static final double MAX_VISION_BIAS_DEG = 8.0;
    private static final double VISION_GAIN_PER_NEW_FRAME = 0.12;
    private static final double MAX_PAIR_DISAGREEMENT_DEG = 10.0;

    // Preserve V3's mechanical limits and starting gains.
    private static final int MAX_TURRET_TICKS = 350;
    private static final double TICKS_PER_DEGREE = 385.0 / 90.0; //was 385
    private static final double MAX_POWER = 0.60;
    private static final double MOTOR_SIGN = 1.0; // Same convention as V3.
    private static final double POSITION_TOLERANCE_DEG = 0.5;
    private static final double MANUAL_POWER = 0.40;

    private double kP = 0.04; //was 0.04
    private double kFF = -0.003;

    public enum BlueCell { AUDIENCE, FAR }
    public enum Mode { AUTOMATIC, MANUAL }

    private BlueCell selectedCell = BlueCell.AUDIENCE;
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
    private double desiredDeg, actualDeg, angleError, yawRate, motorPower;
    private double visionBiasDeg = 0.0;
    private double cameraTx = Double.NaN;
    private boolean matchedTags = false;
    private long lastCameraTimestamp = Long.MIN_VALUE;
    private boolean reachable = false;

    // Default initialization for known-position tests: turret is physically forward.
    public void init(HardwareMap hardwareMap, Pose startingPose) {
        init(hardwareMap, startingPose, false);
    }

    // restoreAutoZero=true for TeleOp after autonomous.
    // This preserves the original 0-degree encoder reference even if the
    // turret ended autonomous pointing sideways.
    public void init(HardwareMap hardwareMap, Pose startingPose, boolean restoreAutoZero) {
        motor = hardwareMap.get(DcMotorEx.class, "turret");
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);

        // Manual tests: establish a new center with turret facing forward.
        // Auto -> TeleOp: reuse the center established during autonomous INIT.
        if (restoreAutoZero) {
            if (!TurretZeroStorage.hasSavedZero()) {
                fault("No saved autonomous turret encoder zero");
                return;
            }
            centerTicks = TurretZeroStorage.getSavedZero();
        } else {
            centerTicks = motor.getCurrentPosition();
        }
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
            limelight.pipelineSwitch(BLUE_PIPELINE);
            limelight.start();
            cameraAvailable = true;
        } catch (RuntimeException ex) {
            cameraAvailable = false;
            limelight = null;
        }
        ready = true;
    }

    // Autonomous initialization: the autonomous Follower already owns Pinpoint.
    // Do not create a second localizer or reset its pose here.
    public void initForAuto(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "turret");
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);

        // Turret must physically face forward when autonomous INIT is pressed.
        // Save this center for the TeleOp transition (do NOT reset encoder later).
        TurretZeroStorage.clear();
        centerTicks = motor.getCurrentPosition();
        TurretZeroStorage.save(centerTicks);
        localizer = null; // Autonomous supplies the pose via updateFromPose().
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "Pinpoint");
        selectAudienceCell();

        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(BLUE_PIPELINE);
            limelight.start();
            cameraAvailable = true;
        } catch (RuntimeException ex) {
            cameraAvailable = false;
            limelight = null;
        }
        ready = true;
    }

    // Use the current pose from the autonomous Pedro Follower.
    // Call immediately after follower.update() each loop.
    // manualStick is normally zero during autonomous.
    public void updateFromPose(Pose pose, double manualStick) {
        if (!ready || motor == null) return;
        actualDeg = getTurretTicks() / TICKS_PER_DEGREE;
        matchedTags = false;
        cameraTx = Double.NaN;

        if (mode == Mode.MANUAL) {
            setSafePower(Range.clip(manualStick, -1, 1) * MANUAL_POWER);
            return;
        }

        poseFault = false;
        faultReason = "";
        try {
            if (pose == null || !finite(pose.x(), pose.y(), pose.heading())) {
                fault("Invalid Pedro follower pose");
                return;
            }

            robotX = pose.x();
            robotY = pose.y();
            headingDeg = Math.toDegrees(pose.heading());
            // Follower already updated the Pinpoint hardware this loop.
            yawRate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
            if (!Double.isFinite(yawRate)) yawRate = 0;

            if (!finite(targetX, targetY, TURRET_FORWARD, TURRET_LEFT)) {
                fault("Enter all V6 target/turret offsets");
                return;
            }

            double h = pose.heading();
            double turretX = robotX + TURRET_FORWARD * Math.cos(h) - TURRET_LEFT * Math.sin(h);
            double turretY = robotY + TURRET_FORWARD * Math.sin(h) + TURRET_LEFT * Math.cos(h);
            double baseAngle = wrap(Math.toDegrees(Math.atan2(targetY - turretY, targetX - turretX) - h));

            readVisionCorrection(Math.hypot(targetX - turretX, targetY - turretY));
            // Apply the same position-dependent correction in Auto and TeleOp.
            // The reachability check includes the corrected target.
            desiredDeg = wrap(baseAngle + approachCorrectionDeg() + visionBiasDeg);
            reachable = Math.abs(desiredDeg * TICKS_PER_DEGREE) <= MAX_TURRET_TICKS;
            if (!reachable) { stopMotor(); return; }

            angleError = wrap(desiredDeg - actualDeg);
            double output = (Math.abs(angleError) < POSITION_TOLERANCE_DEG ? 0 : kP * angleError)
                    + kFF * yawRate;
            setSafePower(Range.clip(output * MOTOR_SIGN, -MAX_POWER, MAX_POWER));
        } catch (RuntimeException ex) {
            fault("Auto turret exception: " + ex.getClass().getSimpleName());
        }
    }

    public void selectAudienceCell() { selectCell(BlueCell.AUDIENCE, BLUE_AUDIENCE_X, BLUE_AUDIENCE_Y); }
    public void selectFarCell() { selectCell(BlueCell.FAR, BLUE_FAR_X, BLUE_FAR_Y); }
    private void selectCell(BlueCell cell, double x, double y) {
        selectedCell = cell;
        targetX = x;
        targetY = y;
        visionBiasDeg = 0;
        lastCameraTimestamp = Long.MIN_VALUE;
    }

    public void setManualMode(boolean manual) {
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

        // Faults apply only to the current update; valid readings resume tracking.
        poseFault = false;
        faultReason = "";
        try {
            localizer.update();
            Pose pose = localizer.pose();
            if (pose == null || !finite(pose.x(), pose.y(), pose.heading())) {
                fault("Invalid Pinpoint pose"); return;
            }
            robotX = pose.x();
            robotY = pose.y();
            headingDeg = Math.toDegrees(pose.heading());
            yawRate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
            // An invalid yaw rate only disables feedforward for this cycle.
            if (!Double.isFinite(yawRate)) yawRate = 0;

            if (!finite(targetX, targetY, TURRET_FORWARD, TURRET_LEFT)) {
                fault("Enter all V6 target/turret offsets"); return;
            }

            double h = pose.heading();
            double turretX = robotX + TURRET_FORWARD * Math.cos(h) - TURRET_LEFT * Math.sin(h);
            double turretY = robotY + TURRET_FORWARD * Math.sin(h) + TURRET_LEFT * Math.cos(h);
            double baseAngle = wrap(Math.toDegrees(Math.atan2(targetY - turretY, targetX - turretX) - h));

            // Only a NEW, recent frame from the correct CELL may alter our aim.
            readVisionCorrection(Math.hypot(targetX - turretX, targetY - turretY));
            // Apply the same position-dependent correction in Auto and TeleOp.
            // The reachability check includes the corrected target.
            desiredDeg = wrap(baseAngle + approachCorrectionDeg() + visionBiasDeg);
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

    // Signed angle of approach measured from the selected CELL's inward-facing
    // shooting direction, not from the chassis heading or turret encoder.
    // Pedro field convention: Audience CELL is approached from lower Y and
    // Far CELL from higher Y. The robot's X/Y reference, rather than the
    // rotating turret pivot, makes this correction independent of heading.
    // For a positive correction, aim farther across the opening; the angular
    // sign automatically reverses for the opposite CELL and lateral approach.
    private double approachCorrectionDeg() {
        double dx = targetX - robotX;
        double dy = targetY - robotY;
        boolean audience = selectedCell == BlueCell.AUDIENCE;
        double forwardDistance = audience ? dy : -dy;

        // This experimental correction is only for shots from the front
        // side of the selected CELL. Leave the original aim unchanged on
        // or behind the plane of the opening.
        if (!finite(dx, forwardDistance) || forwardDistance <= 0.0) return 0.0;

        double signedLateral = audience ? -dx : dx;
        double approachDeg = Math.toDegrees(Math.atan2(signedLateral, forwardDistance));
        return APPROACH_CORRECTION * approachDeg;
    }

    private void readVisionCorrection(double distanceInches) {
        // Use only tags from the selected Blue CELL:
        // Audience: 38,39,40,41 / Far: 42,43,44,45.
        // Assumed physical offsets from CELL center, left to right (VERIFY blue geometry):
        // 165 mm left, 70 mm left, 70 mm right, 165 mm right.
        if (!cameraAvailable || limelight == null) return;
        try {
            LLResult result = limelight.getLatestResult();
            if (result == null || !result.isValid() || result.getStaleness() > MAX_FRAME_AGE_MS) return;
            long timestamp = result.getControlHubTimeStamp();
            if (timestamp <= lastCameraTimestamp) return;
            lastCameraTimestamp = timestamp;

            // Distance estimate from Pinpoint. This is an approximation,
            // especially if the CELL is tilted or viewed at an angle.
            if (!Double.isFinite(distanceInches) || distanceInches <= 0) return;
            double distanceMm = distanceInches * 25.4;
            int firstTag = selectedCell == BlueCell.AUDIENCE ? 38 : 42;
            double[] offsetsLeftMm = {165, 70, -70, -165};
            double sumCenterTx = 0;
            int count = 0;

            for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
                int index = f.getFiducialId() - firstTag;
                if (index < 0 || index >= 4) continue;
                double tx = f.getTargetXDegrees();
                if (!Double.isFinite(tx)) continue;

                // Tag left of CELL center -> center lies to camera right.
                // Convert its physical horizontal offset into an approximate
                // angular offset using range to the CELL.
                double offsetAngleDeg = Math.toDegrees(
                        Math.atan2(offsetsLeftMm[index], distanceMm));
                sumCenterTx += tx + offsetAngleDeg;
                count++;
            }

            if (count == 0) return;
            cameraTx = sumCenterTx / count;
            matchedTags = true;
            if (!ENABLE_VISION_CORRECTION || Math.abs(cameraTx) > MAX_ACCEPTED_TX_DEG) return;

            // Keep the existing accumulated, capped vision correction.
            // Positive Limelight tx means right; positive turret ticks mean left.
            visionBiasDeg = Range.clip(
                    visionBiasDeg - VISION_GAIN_PER_NEW_FRAME * cameraTx,
                    -MAX_VISION_BIAS_DEG, MAX_VISION_BIAS_DEG);
        } catch (RuntimeException ex) {
            // Bad camera data never stops Pinpoint tracking.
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

    // Temporary fault: next automatic update can recover.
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
    public int getCenterEncoderTicks() { return centerTicks; }
    public int getRawEncoderTicks() { return motor == null ? 0 : motor.getCurrentPosition(); }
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
    public BlueCell getSelectedCell() { return selectedCell; }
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
