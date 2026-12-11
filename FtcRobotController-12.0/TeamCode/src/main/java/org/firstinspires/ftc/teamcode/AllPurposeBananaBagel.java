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

@Autonomous(name = "Everything Bagel")
public class AllPurposeBananaBagel extends OpMode {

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

    private static final double INTAKE_START_FRACTION = 0.5; // 0.5 = halfway, change to tune

    private boolean halfwayArmed = false;
    private Pose halfwayStart, halfwayEnd;

    private Command armIntakeHalfway(Pose from, Pose to) {
        return instant(() -> {
            halfwayStart = from;
            halfwayEnd = to;
            halfwayArmed = true;
        });
    }

    private void updateHalfwayIntake() {
        if (!halfwayArmed) return;
        Pose p = follower.pose();
        double total = Math.hypot(halfwayEnd.x() - halfwayStart.x(), halfwayEnd.y() - halfwayStart.y());
        double done = Math.hypot(p.x() - halfwayStart.x(), p.y() - halfwayStart.y());
        if (done >= total * INTAKE_START_FRACTION) {
            intake.setPower(INTAKE_IN_POWER);
            halfwayArmed = false;
        }
    }

    // ---------------- Hardware ----------------
    private Follower follower;
    private DcMotorEx shooter;
    private DcMotor intake;
    private Servo gateLeft, gateRight;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(57.5989, 8.7994, 270);
    private final Pose path1 = poseFactory.of(8.0339, 13.73, 270);
    private final Pose point2Start = poseFactory.of(8.0339, 13.73, 270);
    private final Pose point2 = poseFactory.of(7.7168, 9.0868, 270);
    private final Pose point3Start = poseFactory.of(7.7168, 9.0868, 270);
    private final Pose point3 = poseFactory.of(16.8015, 97.0783, 0);
    private final Pose point3Control1 = poseFactory.of(48.0916, 41.7583, 0);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }


    // ---------------- Shooter commands ----------------
    private Command shoot() {
        return sequential(
                instant(() -> shooter.setVelocity(SHOOTER_VELOCITY_TPS)), // spin up
                waitUntil(() -> Math.abs(shooter.getVelocity() - SHOOTER_VELOCITY_TPS) <= SHOOTER_VELOCITY_TOLERANCE_TPS),
                instant(() -> {                                           // open gate + feed
                    gateLeft.setPosition(GATE_LEFT_OPEN);
                    gateRight.setPosition(GATE_RIGHT_OPEN);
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
                shoot(),

                follow(follower, path1()),                         // yellow
                instant(() -> intake.setPower(INTAKE_IN_POWER)),   // intake ON

                follow(follower, path2()),                         // red
                waitMs(2000),                                      // keep intaking for 2 seconds
                instant(() -> intake.setPower(0)),                 // intake OFF

                follow(follower, path3())                         // blue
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