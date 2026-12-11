package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.AutoPoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robotsystems.Flywheel2;
import org.firstinspires.ftc.teamcode.robotsystems.Flywheel3;
import org.firstinspires.ftc.teamcode.robotsystems.Intake;
import org.firstinspires.ftc.teamcode.robotsystems.Pollinator;
import org.firstinspires.ftc.teamcode.turrettracking.TurretTrackerV4Blue;
//import com.acmerobotics.dashboard.config.Config;

@Disabled
@Autonomous(name = "BlueBackTrackingHE")
public class BlueBackTrackingHE extends OpMode {

    private Follower follower;

    Intake intake = new Intake();
    Flywheel3 fly = new Flywheel3();
    Pollinator pollinator = new Pollinator();

    // BLUE HYBRID TURRET TRACKER
    private final TurretTrackerV4Blue turret =
            new TurretTrackerV4Blue();

    private final PoseFactory poseFactory =
            PoseFactory.degrees();

    // ========================================
    // BLUE POSES
    // REFLECTED ACROSS Y AND THEN X
    // ========================================

    private final Pose startPose =
            poseFactory.of(82, 135, 270);

    private final Pose scorePose =
            poseFactory.of(82.6184, 131.1046, 0);

    private final Pose collectPose =
            poseFactory.of(118, 134, 5);

    private final Pose collectPF =
            poseFactory.of(139.5, 135, 2);

    private final Pose controlPose =
            poseFactory.of(120, 120, 180);

    private final Pose scoreAgainPose =
            poseFactory.of(92, 14, 138);
 private final Pose flowerupPose = poseFactory.of(92,35,270);
    private final Pose flowerupinPose = poseFactory.of(92,24,270);

    private final Pose controlPoseToFLower =
            poseFactory.of(120, 72, 0);//72

    private final Pose collectflowerpose =
            poseFactory.of(107.0364, 97.0809, 0);

    private final Pose collectflowerinpose =
            poseFactory.of(130.9221, 97.3073, 359.3789);

    private final Pose scoreflowerpose =
            poseFactory.of(92, 14, 139);

    private final Pose controlpose2 =
            poseFactory.of(119, 72, 0);

    private final Pose controlposetopark =
            poseFactory.of(119, 96, 0);

    private final Pose parkPose =
            poseFactory.of(127, 52, 0);


    // ========================================
    // PATHS
    // ========================================

    private Path startToScore() {
        return line(startPose, scorePose)
                .linear(startPose, scorePose);
    }

    private Path collectPath() {
        return line(scorePose, collectPose)
                .linear(scorePose, collectPose);
    }

    private Path collectFP2() {
        return line(collectPose, collectPF)
                .linear(collectPose, collectPF)
                .with(
                        Constants.foresightConfig
                                .maxPathSpeed.at(0.2),

                        Constants.foresightConfig
                                .maxDecelerationScale.at(0.03),

                        Constants.foresightConfig
                                .brakeAggression.at(0.8)
                );
    }

    private Path scoreAgainPath() {
        return curve(
                collectPF, controlPose, scoreAgainPose
        ).linear(collectPF, scoreAgainPose);
    }
private Path flowerupPath(){
        return line(scoreAgainPose,flowerupPose)
                .linear(scoreAgainPose,flowerupPose);

}
    private Path flowerupinPath(){
        return line(flowerupPose,flowerupinPose)
                .linear(flowerupPose,flowerupinPose);

    }
    private Path scoreflowerupPath(){
        return line(flowerupinPose,scoreAgainPose)
                .linear(flowerupinPose,scoreAgainPose);

    }


    private Path flowerPath() {
        return curve(
                scoreAgainPose,
                controlPoseToFLower,
                collectflowerpose
        ).linear(scoreAgainPose, collectflowerpose);
    }

    private Path flowerinPath() {
        return line(collectflowerpose, collectflowerinpose)
                .linear(collectflowerpose, collectflowerinpose)
                .with(
                        Constants.foresightConfig
                                .maxDecelerationScale.at(0.05),

                        Constants.foresightConfig
                                .brakeAggression.at(0.8)
                );
    }

    private Path scoreflowerpath() {
        return curve(
                collectflowerinpose,
                controlpose2,
                scoreflowerpose
        ).linear(collectflowerinpose, scoreflowerpose);
    }

    private Path park() {
        return curve(
                scoreflowerpose,
                controlposetopark,
                parkPose
        ).linear(scoreflowerpose, parkPose);
    }


    // ========================================
    // FOLLOW TIMEOUT
    // ========================================

    private Command followTimeout(Path path, long timeoutMs) {
        return race(
                follow(follower, path),
                waitMs(timeoutMs)
        );
    }


    // ========================================
    // AUTONOMOUS ROUTINE
    // ========================================

    private Command autoRoutine() {
        return sequential(

                instant(() -> turret.selectFarCell()),
                // FIRST SHOOTING SEQUENCE
                instant(() -> fly.setTargetRPM(2325)),
                waitMs(2500),

                instant(() -> intake.intakeShoot()),
                waitMs(1500),

                followTimeout(startToScore(), 1000),

                instant(() -> intake.intakeDontShoot()),
                instant(() -> fly.setTargetRPM(2300)),


                // FIRST COLLECTION SEQUENCE
                followTimeout(collectPath(), 1000),

                followTimeout(collectFP2(), 3000),


                // SWITCH FROM BLUE AUDIENCE CELL
                // TO BLUE FAR CELL
                instant(() -> turret.selectAudienceCell()),


                // SECOND SHOOTING SEQUENCE
                instant(() -> fly.setTargetRPM(2350)),

                followTimeout(scoreAgainPath(), 6000),
                waitMs(1250),
                instant(() -> intake.intakeShoot()),
                waitMs(2000),

                followTimeout(flowerupPath(), 3000),

                followTimeout(flowerupinPath(), 3000),
                waitMs(1500),
                instant(() -> fly.setTargetRPM(2350)),
                waitMs(500),

                followTimeout(scoreAgainPath(), 6000),

                instant(() -> pollinator.pollinatorUp()),
                waitMs(1250),
                instant(() -> intake.intakeShoot()),
                waitMs(2000),

                // FLOWER COLLECTION SEQUENCE
                followTimeout(flowerPath(), 1000),

                instant(() -> pollinator.pollinatorDown()),

                instant(() -> intake.intakeDontShoot()),

                followTimeout(flowerinPath(), 1000),

                waitMs(1500),

                instant(() -> fly.setTargetRPM(2350)),

                waitMs(500),

                instant(() -> pollinator.pollinatorUp()),


                // THIRD SHOOTING SEQUENCE
                followTimeout(scoreflowerpath(), 3000),

                waitMs(2050),

                instant(() -> intake.intakeShoot()),

                waitMs(2000),


                // PARKING SEQUENCE
                instant(() -> intake.intakeDontShoot()),

                followTimeout(park(), 1000)
        );
    }


    // ========================================
    // INIT
    // ========================================

    @Override
    public void init() {

        fly.init(hardwareMap);
        intake.init(hardwareMap);
        pollinator.init(hardwareMap);

        Scheduler.reset();

        // Initialize Pedro Pathing
        follower = Constants.create(hardwareMap);

        // Set BLUE starting position
        follower.setPose(startPose);
        follower.update();

        // Initialize BLUE turret tracker.
        // Physically point turret straight forward
        // before pressing INIT.
        turret.initForAuto(hardwareMap);

        // Begin tracking the BLUE Audience CELL.
        turret.selectAudienceCell();

        telemetry.addLine("Autonomous Initialized");
        telemetry.addLine("V4 Hybrid Turret: Blue Audience CELL");

        telemetry.addData("Starting X", startPose.x());
        telemetry.addData("Starting Y", startPose.y());

        telemetry.addData(
                "Starting Heading",
                Math.toDegrees(startPose.heading())
        );

        telemetry.update();

        // Clear previously stored autonomous pose.
        AutoPoseStorage.clear();
    }


    // ========================================
    // START
    // ========================================

    @Override
    public void start() {
        schedule(autoRoutine());
    }


    // ========================================
    // LOOP
    // ========================================

    @Override
    public void loop() {

        fly.update();
        // Update Pedro Pathing and Pinpoint.
        follower.update();

        // Execute autonomous commands.
        Scheduler.execute();

        // Share Pedro's measured pose with
        // the BLUE hybrid turret tracker.
        // Zero indicates no manual turret input.
        turret.updateFromPose(follower.pose(), 0);


        // ====================================
        // PEDRO TELEMETRY
        // ====================================

        telemetry.addData("X", follower.pose().x());

        telemetry.addData("Y", follower.pose().y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData(
                "Follower Mode",
                follower.mode()
        );

        telemetry.addData(
                "Path Completion",
                follower.completion()
        );

        telemetry.addData(
                "Distance Remaining",
                follower.remainingDistance()
        );


        // ====================================
        // BLUE TURRET TELEMETRY
        // ====================================

        telemetry.addData(
                "Turret desired",
                "%.1f deg",
                turret.getDesiredTurretAngle()
        );

        telemetry.addData(
                "Turret actual",
                "%.1f deg",
                turret.getActualTurretAngle()
        );

        telemetry.addData(
                "Vision bias",
                "%.2f deg",
                turret.getVisionBiasDeg()
        );

        telemetry.addData(
                "Matched Blue tags",
                turret.hasMatchedTags()
        );

        telemetry.addData(
                "Turret reachable",
                turret.isTargetReachable()
        );

        telemetry.update();
    }


    // ========================================
    // STOP
    // ========================================

    @Override
    public void stop() {

        // Save actual final position from Pinpoint
        // for use during TeleOp.
        if (follower != null && follower.pose() != null) {

            Pose finalPose = follower.pose();

            AutoPoseStorage.save(finalPose);

            OpModeStorage.autonomousEndPose = finalPose;
        }

        // Stop turret motor and Limelight.
        turret.stop();
    }
}