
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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.AutoPoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robotsystems.Flywheel2;
import org.firstinspires.ftc.teamcode.robotsystems.Intake;
import org.firstinspires.ftc.teamcode.robotsystems.Pollinator;
import org.firstinspires.ftc.teamcode.turrettracking.TurretZeroStorage;
//import com.acmerobotics.dashboard.config.Config;
@Disabled
@Autonomous(name = "BlueBackNoTracking")
public class BlueBackNoTracking extends OpMode {

    private Follower follower;

    Intake intake = new Intake();
    Flywheel2 fly = new Flywheel2();
    Pollinator pollinator = new Pollinator();

    // Fixed turret position throughout autonomous. No target tracking.
    private DcMotorEx turretMotor;
    private int turretStartTicks;
    // Low maximum power to resist motion at the initial angle.
    private static final double TURRET_HOLD_POWER = 0.15;

    private final PoseFactory poseFactory =
            PoseFactory.degrees();

    // ========================================
    // BLUE POSES
    // REFLECTED ACROSS Y AND THEN X
    // ========================================

    private final Pose startPose =
            poseFactory.of(87, 135, 270);

    private final Pose scorePose =
            poseFactory.of(90, 131.1046, 0);

    private final Pose collectPose =
            poseFactory.of(118, 134, 5);

    private final Pose collectPF =
            poseFactory.of(139.5, 135, 2);

    private final Pose controlPose =
            poseFactory.of(120, 120, 180); //was 125,120,180

    private final Pose scoreAgainPose =
            poseFactory.of(92, 14, 106);

    private final Pose controlPoseToFLower =
            poseFactory.of(120, 72, 0);//72

    private final Pose collectflowerpose =
            poseFactory.of(107.0364, 97.0809, 0);

    private final Pose collectflowerinpose =
            poseFactory.of(130.9221, 97.3073, 359.3789);

    private final Pose outofflowercontrolpose = poseFactory.of(111, 97, 360);

    private final Pose scoreflowerpose =
            poseFactory.of(92, 14, 106);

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
                collectPF,
                controlPose,
                scoreAgainPose
        ).linear(collectPF, scoreAgainPose);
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
                collectflowerinpose,outofflowercontrolpose,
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



                // SECOND SHOOTING SEQUENCE
                instant(() -> fly.setTargetRPM(2350)),

                followTimeout(scoreAgainPath(), 6000),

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




                // THIRD SHOOTING SEQUENCE
                followTimeout(scoreflowerpath(), 3000),
                instant(() -> pollinator.pollinatorUp()),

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

        // Save a fresh pose and the turret's forward-facing encoder zero.
        // Physically point the turret straight forward before INIT.
        AutoPoseStorage.clear();
        TurretZeroStorage.clear();

        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretMotor.setPower(0);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Do NOT reset the encoder: TeleOp must inherit the same readings.
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretStartTicks = turretMotor.getCurrentPosition();
        TurretZeroStorage.save(turretStartTicks);

        // Actively hold the initial angle relative to the robot.
        // This does not use Pinpoint or Limelight for aiming.
        turretMotor.setTargetPosition(turretStartTicks);
        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretMotor.setPower(TURRET_HOLD_POWER);

        telemetry.addLine("Autonomous Initialized");
        telemetry.addLine("Turret fixed at starting encoder position");
        telemetry.addData("Turret hold ticks", turretStartTicks);

        telemetry.addData("Starting X", startPose.x());
        telemetry.addData("Starting Y", startPose.y());

        telemetry.addData(
                "Starting Heading",
                Math.toDegrees(startPose.heading())
        );

        telemetry.update();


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

        // Update Pedro Pathing and Pinpoint.
        follower.update();

        // Execute autonomous commands.
        Scheduler.execute();

        // The turret motor remains in RUN_TO_POSITION, holding
        // the same encoder angle while the drivetrain moves.
        // Do not call any vision- or pose-based turret tracker.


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


        telemetry.addData("Turret hold target", turretStartTicks);
        telemetry.addData("Turret encoder", turretMotor.getCurrentPosition());
        telemetry.addData("Turret hold error", turretStartTicks - turretMotor.getCurrentPosition());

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

        // Release active hold, retain BRAKE and the encoder reading.
        if (turretMotor != null) {
            turretMotor.setPower(0);
            turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }
}
