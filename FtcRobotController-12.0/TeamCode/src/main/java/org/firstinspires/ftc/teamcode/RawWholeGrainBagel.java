package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;   // CHECK: import path may differ in your Ivy version
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.commands.Commands.waitMs;    // CHECK: import path may differ in your Ivy version
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Burnt Bagel")
public class RawWholeGrainBagel extends OpMode {

    // ---------------- Shooter settings (same as TeleOp) ----------------
    private static final double SHOOTER_VELOCITY_TPS = 1800.0; // TeleOp SHOOTER_MANUAL_VELOCITY
    private static final double SHOOTER_VELOCITY_TOLERANCE_TPS = 50.0; // Wait for target +-50 TPS
    private static final double PIDF_P = 100.0, PIDF_I = 0.0, PIDF_D = 0.0, PIDF_F = 15.0;
    private static final long FEED_MS = 2500;      // how long the gate stays open (TeleOp SERVO_TIMER_HOLD_MS)
    private static final double INTAKE_IN_POWER = 0.7;

    // Gate servos: TeleOp pos1 = 0 deg, pos2 = 120 deg of 0-180, right servo reversed
    private static final double GATE_LEFT_CLOSED = 0.0;
    private static final double GATE_LEFT_OPEN = 120.0 / 180.0;
    private static final double GATE_RIGHT_CLOSED = 1.0 - GATE_LEFT_CLOSED;
    private static final double GATE_RIGHT_OPEN = 1.0 - GATE_LEFT_OPEN;

    private static final long START_DELAY_MS = 7000;

    // ---------------- Hardware ----------------
    private Follower follower;
    private DcMotorEx shooter;
    private DcMotor intake;
    private Servo gateLeft, gateRight;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.3983, 132.1408, 90);
    private final Pose path1 = poseFactory.of(13.4015, 116.743, 90);
    private final Pose path1Control1 = poseFactory.of(66.1946, 97.3099, 0);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    // ---------------- Shooter commands ----------------
    private Command shoot() {
        return sequential(
                instant(() -> shooter.setVelocity(SHOOTER_VELOCITY_TPS)), // spin up
                waitUntil(() -> Math.abs(shooter.getVelocity() - SHOOTER_VELOCITY_TPS) <= SHOOTER_VELOCITY_TOLERANCE_TPS),
                instant(() -> {                                           // open gate + feed
                    gateLeft.setPosition(GATE_LEFT_OPEN);
                    gateRight.setPosition(GATE_RIGHT_OPEN);
                    intake.setPower(INTAKE_IN_POWER);
                }),
                waitMs(FEED_MS),
                instant(() -> {                                           // close gate, stop everything
                    gateLeft.setPosition(GATE_LEFT_CLOSED);
                    gateRight.setPosition(GATE_RIGHT_CLOSED);
                    intake.setPower(0);
                    shooter.setVelocity(0);
                })
        );
    }

    private Command autoRoutine() {
        return sequential(
                waitMs(START_DELAY_MS),       // delay first
                shoot(),
                follow(follower, path1())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotor.Direction.FORWARD); // TeleOp REVERSE_SHOOTER = false
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setVelocityPIDFCoefficients(PIDF_P, PIDF_I, PIDF_D, PIDF_F);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        gateLeft = hardwareMap.get(Servo.class, "GateLeft");
        gateRight = hardwareMap.get(Servo.class, "GateRight");
        gateLeft.setPosition(GATE_LEFT_CLOSED);
        gateRight.setPosition(GATE_RIGHT_CLOSED);
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Shooter vel", shooter.getVelocity());
        telemetry.addData("Follower mode", follower.mode());

        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.setVelocity(0);
        intake.setPower(0);
    }
}