package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.AutoPoseStorage;
import org.firstinspires.ftc.teamcode.turrettracking.TurretZeroStorage;
import org.firstinspires.ftc.teamcode.robotsystems.Flywheel2;
import org.firstinspires.ftc.teamcode.robotsystems.Intake;
import org.firstinspires.ftc.teamcode.robotsystems.Pollinator;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.Command;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.*;

import com.pedropathing.paths.Path;

@Autonomous(name = "BlueAudienceV2")
public class BlueAudienceV2 extends OpMode {

    private Follower follower;
    Intake intake = new Intake();
    Flywheel2 fly = new Flywheel2();

    Pollinator pollinator = new Pollinator();

    // The turret is never commanded to move in this autonomous.
    // We only read its current encoder reference for the following TeleOp.
    private DcMotorEx turretMotor;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // POSES - COORDENADAS
    // POSES - COORDENADAS
    private final Pose startPose = poseFactory.of(82.25, 7.5, 90);
    private final Pose collectflowerpose = poseFactory.of(100, 38.5, 270);
    private final Pose collectflowerinpose = poseFactory.of(100
            , 10, 270);//y was 16
    private final Pose controlpose = poseFactory.of(99.5, 60.5, 270);
    private final Pose scoreflowerpose = poseFactory.of(80.5, 9.5, 90);//90
    private final Pose controltoparkpose = poseFactory.of(127, 0, 270);

    private final Pose parkPose = poseFactory.of(135, 27.2322, 270);

    // PATHS

    private Path startToScore() {
        return curve(startPose,controlpose,collectflowerpose)
                .linear(startPose, collectflowerpose)
                ;
    }
    private Path scoreflowerinpath(){
        return line(collectflowerpose,collectflowerinpose)
                .linear(collectflowerpose,collectflowerinpose)
                .with(
                        Constants.foresightConfig.maxDecelerationScale.at(0.1),
                        Constants.foresightConfig.brakeAggression.at(0.8));

    }


    private Path scoreflowerpath() {
        return curve(collectflowerpose,controlpose, scoreflowerpose)
                .linear(collectflowerpose, scoreflowerpose);}
    // .with(
    //          Constants.foresightConfig.maxDecelerationScale.at(0.1),
    //         Constants.foresightConfig.brakeAggression.at(0.8)
    //   );
    // }

    private Path park() {
        return curve(scoreflowerpose,controlpose,controltoparkpose, parkPose)
                .linear(scoreflowerpose, parkPose);
    }

    // =========================
    // FOLLOW TIMEOUT
    // =========================

    private Command followTimeout(Path path, long timeoutMs) {
        return race(
                follow(follower, path),
                waitMs(timeoutMs)
        );
    }

    // AUTONOMOUS ROUTINE

    private Command autoRoutine() {
        return sequential(
                instant(() -> pollinator.pollinatorUp()),
                instant(() -> fly.setTargetRPM(2450)),
                waitMs(10000), //3000
                instant(() -> intake.intakeShoot()),
                waitMs(1500),

                // Ir al primer SCORE
                followTimeout(startToScore(), 5000),

                instant(() -> intake.intakeDontShoot()),
                instant(() -> fly.setTargetRPM(2450)),
                instant(() -> pollinator.pollinatorDown()),
                followTimeout(scoreflowerinpath(), 2000),
                waitMs(2000),



                followTimeout(scoreflowerpath(), 4000),

                instant(() -> pollinator.pollinatorUp()),
                instant(() -> intake.intakeShoot()),

                waitMs(2000),
                //instant(() -> pollinator.pollinatorDown()),


                followTimeout(park(), 2000));
    }

    // =========================
    // INIT
    // =========================

    @Override
    public void init() {
        fly.init(hardwareMap);
        intake.init(hardwareMap);
        pollinator.init(hardwareMap);
        Scheduler.reset();

        // Remove leftover data from previous Red/Blue autonomous runs.
        AutoPoseStorage.clear();
        TurretZeroStorage.clear();

        // BEFORE INIT, physically point the turret straight ahead (0 degrees).
        // Read and save encoder zero WITHOUT commanding any turret movement.
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        TurretZeroStorage.save(turretMotor.getCurrentPosition());

        follower = Constants.create(hardwareMap);

        follower.setPose(startPose);
        follower.update();

        telemetry.addLine("Autonomous Initialized");
        telemetry.addLine("Turret zero saved; turret not tracking");
        telemetry.update();
    }

    // =========================
    // START
    // =========================

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    // =========================
    // LOOP
    // =========================

    @Override
    public void loop() {

        //fly.setTargetRPM(2325);//was2450

        follower.update();

        Scheduler.execute();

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

        telemetry.update();
    }

    // =========================
    // STOP
    // =========================

    @Override
    public void stop() {

        if (follower != null && follower.pose() != null) {
            Pose finalPose = follower.pose();

            // Preserve the original pose transfer, and also make it available
            // to Blue TeleOp via AutoPoseStorage.
            OpModeStorage.autonomousEndPose = finalPose;
            AutoPoseStorage.save(finalPose);
        }
    }
}
