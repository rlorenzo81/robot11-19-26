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
@Disabled

@Autonomous(name = "RedAudienceNoTracking")
public class RedAudienceNoTracking extends OpMode {

    private Follower follower;
    Intake intake = new Intake();
  //  Flywheel fly = new Flywheel();
    Flywheel2 fly = new Flywheel2();

    Pollinator pollinator = new Pollinator();

    // Hold the turret where it starts; no target tracking or Limelight.
    private DcMotorEx turretMotor;
    private int turretStartTicks;
    private static final double TURRET_HOLD_POWER = 0.15;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // POSES - COORDENADAS (UNCHANGED)
    private final Pose startPose = poseFactory.of(55, 7.5, 90); //was 56, 9.6004
    private final Pose scorePose = poseFactory.of(61.3816, 12.8954, 180);//63.3816
    private final Pose collectPose = poseFactory.of(26, 8, 185);
    private final Pose collectPF = poseFactory.of(5.5, 8 , 185);
    private final Pose controlPose = poseFactory.of(36, 90, 0); //was 27,90
    private final Pose scoreAgainPose = poseFactory.of(54.0, 133, 280); //was 52,130,257 changed,
    private final Pose controlPoseToFLower = poseFactory.of(25.0, 72, 180); //changed
    private final Pose collectflowerpose = poseFactory.of(36.9636, 46.9191, 180);// X WAS 32
    private final Pose collectflowerinpose = poseFactory.of(11.0779, 46.6927, 179.3789);//x was 15

    private final Pose outofflowercontrolpose = poseFactory.of(30, 46, 180);
    private final Pose controlpose2 = poseFactory.of(25, 72, 180);

    private final Pose scoreflowerpose = poseFactory.of(54, 133, 280); // was 52, 130, 257 changed

    private final Pose controlposetopark = poseFactory.of(25, 48, 180);
    private final Pose parkPose = poseFactory.of(17, 92, 180);

    // PATHS (UNCHANGED)
    private Path startToScore() {
        return line(startPose, scorePose)
                .linear(startPose, scorePose);
    }
    private Path collectPath() {
        return line(scorePose, collectPose)
                .linear(scorePose, collectPose);
    }
    //private Path collectFP() {
     //   return line(collectPose, collectPF)
               // .linear(collectPose, collectPF)
               // .with(
              //          Constants.foresightConfig.maxDecelerationScale.at(0.1),
              //         Constants.foresightConfig.brakeAggression.at(0.8)
             //   );
   // }
    private Path collectFP2() {
        return line(collectPose, collectPF)
                .linear(collectPose, collectPF)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.2),
                        Constants.foresightConfig.maxDecelerationScale.at(0.03),
                        Constants.foresightConfig.brakeAggression.at(0.8));
    }
    private Path scoreAgainPath() {
        return curve(collectPF, controlPose, scoreAgainPose)
                .linear(collectPF, scoreAgainPose);
    }
    private Path flowerPath() {
        return curve(scoreAgainPose,controlPoseToFLower, collectflowerpose)
                .linear(scoreAgainPose, collectflowerpose);
    }
    private Path flowerinPath() {
        return line(collectflowerpose, collectflowerinpose)
                .linear(collectflowerpose, collectflowerinpose)
                .with(
                        Constants.foresightConfig.maxDecelerationScale.at(0.05),
                        Constants.foresightConfig.brakeAggression.at(0.8));
    }
    private Path scoreflowerpath() {
        return curve(collectflowerinpose,outofflowercontrolpose,controlpose2, scoreflowerpose)
                .linear(collectflowerinpose, scoreflowerpose);
    }
    private Path park() {
        return curve(scoreflowerpose,controlposetopark, parkPose)
                .linear(scoreflowerpose, parkPose);
    }

    // =========================
    // FOLLOW TIMEOUT (UNCHANGED)
    // =========================
    private Command followTimeout(Path path, long timeoutMs) {
        return race(
                follow(follower, path),
                waitMs(timeoutMs)
        );
    }

    // AUTONOMOUS ROUTINE (UNCHANGED)
    private Command autoRoutine() {
        return sequential(

                instant(() -> fly.setTargetRPM(2325)),
                waitMs(2500), //3000
                instant(() -> intake.intakeShoot()),
                waitMs(1500),

                // Ir al primer SCORE
                followTimeout(startToScore(), 1000),
                instant(() -> intake.intakeDontShoot()),
                instant(() -> fly.setTargetRPM(2300)),


                // Ir a COLLECT
                followTimeout(collectPath(), 1000),

              //  followTimeout(collectFP(), 1000),

                followTimeout(collectFP2(), 3000),

                // Regresar al segundo SCORE
                instant(() -> fly.setTargetRPM(2350)),

              //  follow(follower, scoreAgainPath()),
                followTimeout(scoreAgainPath(), 6000),
                // followTimeout(scoreAgainPath(), 1000),
                // waitMs(2000),
                waitMs(1250),
                instant(() -> intake.intakeShoot()),
                waitMs(2000),

                followTimeout(flowerPath(), 1000),
                instant(() -> pollinator.pollinatorDown()),
                instant(() -> intake.intakeDontShoot()),

                followTimeout(flowerinPath(), 1000),
                waitMs(1500),
                instant(() -> fly.setTargetRPM(2350)),
                waitMs(500),


               // follow(follower, scoreflowerpath()),
                followTimeout(scoreflowerpath(), 3000),
                instant(() -> pollinator.pollinatorUp()),

                waitMs(2050),
                instant(() -> intake.intakeShoot()),
                waitMs(2000),



              //  instant(() -> intake.intakeShoot()),

                // Ir a PARK
                instant(() -> intake.intakeDontShoot()),

                followTimeout(park(), 1000));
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

        follower = Constants.create(hardwareMap);

        follower.setPose(startPose);
        follower.update();

        // Save the forward-facing turret zero for TeleOp.
        // Physically point the turret straight forward before INIT.
        AutoPoseStorage.clear();
        TurretZeroStorage.clear();

        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretMotor.setPower(0);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Do not reset the encoder; TeleOp needs its continuous reading.
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretStartTicks = turretMotor.getCurrentPosition();
        TurretZeroStorage.save(turretStartTicks);

        // Actively hold the same turret angle relative to the chassis.
        // No field target aiming, no Limelight, no turret Pinpoint tracking.
        turretMotor.setTargetPosition(turretStartTicks);
        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretMotor.setPower(TURRET_HOLD_POWER);

        telemetry.addLine("Autonomous Initialized");
        telemetry.addLine("Turret holding starting encoder position");
        telemetry.addData("Turret hold ticks", turretStartTicks);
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
       //fly.update();
        //fly.setTargetRPM(2325);//was2450

        follower.update();

        Scheduler.execute();

        // Turret stays in RUN_TO_POSITION at its starting encoder angle.
        // Do not run any vision- or field-relative turret tracking here.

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

    // =========================
    // STOP
    // =========================
    @Override
    public void stop() {
        // Save the actual final position from Pinpoint.
        if (follower != null && follower.pose() != null) {
            Pose finalPose = follower.pose();
            AutoPoseStorage.save(finalPose);
            OpModeStorage.autonomousEndPose = finalPose;
        }

        // Release active hold without resetting the encoder.
        if (turretMotor != null) {
            turretMotor.setPower(0);
            turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }
}
