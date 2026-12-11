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

@Autonomous(name = "TEST")
public class TestAuto2TIP extends OpMode {

    // ---------------- Shooter settings (same as TeleOp) ----------------
    private static final double SHOOTER_VELOCITY_TPS = 1800.0; // TeleOp SHOOTER_MANUAL_VELOCITY
    private static final double SHOOTER_VELOCITY_TOLERANCE_TPS = 50.0; // Wait for target +-50 TPS
    private static final double PIDF_P = 100.0, PIDF_I = 0.0, PIDF_D = 0.0, PIDF_F = 15.0;
    private static final long FEED_MS = 2500;      // how long the gate stays open (TeleOp SERVO_TIMER_HOLD_MS)
    private static final double INTAKE_IN_POWER = 0.7;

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

    // Gate servos: TeleOp pos1 = 0 deg, pos2 = 120 deg of 0-180, right servo reversed
    private static final double GATE_LEFT_CLOSED = 0.0;
    private static final double GATE_LEFT_OPEN = 120.0 / 180.0;
    private static final double GATE_RIGHT_CLOSED = 1.0 - GATE_LEFT_CLOSED;
    private static final double GATE_RIGHT_OPEN = 1.0 - GATE_LEFT_OPEN;
    // ---------------- Jostle (same as TeleOp intake agitate) ----------------
    private static final double JOSTLE_OUT_POWER = 0.5;
    private static final int JOSTLE_OUT_TICKS = 36;
    private static final long JOSTLE_OUT_TIMEOUT_MS = 150;

    private boolean jostleActive = false;
    private boolean jostleOutDone = false;
    private long jostleStartMs = 0;
    private int jostleStartTicks = 0;

    private Command jostleOn() {
        return instant(() -> {
            jostleStartMs = System.currentTimeMillis();
            jostleStartTicks = intake.getCurrentPosition();
            jostleOutDone = false;
            jostleActive = true;
        });
    }

    private Command jostleOff() {
        return instant(() -> {
            jostleActive = false;
            intake.setPower(0);
        });
    }

    private void updateJostle() {
        if (!jostleActive) return;
        long now = System.currentTimeMillis();
        if (!jostleOutDone) {
            jostleOutDone = jostleStartTicks - intake.getCurrentPosition() >= JOSTLE_OUT_TICKS
                    || now - jostleStartMs >= JOSTLE_OUT_TIMEOUT_MS;
        }
        intake.setPower(jostleOutDone ? INTAKE_IN_POWER : -JOSTLE_OUT_POWER);
    }


    // ---------------- Hardware ----------------
    private Follower follower;
    private DcMotorEx shooter;
    private DcMotor intake;
    private Servo gateLeft, gateRight;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(57.8733, 8.1203, 270);
    private final Pose redFlowerStart = poseFactory.of(7.9019, 7.9131, 270);
    private final Pose redFlowerStartControl1 = poseFactory.of(18.1906, 41.9451, 0);
    private final Pose point2Start = poseFactory.of(7.9019, 7.9131, 270);
    private final Pose point2 = poseFactory.of(59.6072, 133.3563, 90);
    private final Pose point2Control1 = poseFactory.of(33.4771, 42.9325, 0);
    private final Pose point2Control2 = poseFactory.of(0, 129.8842, 0);
    private final Pose point2Control3 = poseFactory.of(62.345, 113.5315, 0);
    private final Pose point3Start = poseFactory.of(59.6072, 133.3563, 90);
    private final Pose point3 = poseFactory.of(133.0302, 134.2279, 90);
    private final Pose point3Control1 = poseFactory.of(130.8469, 109.1456, 0);
    private final Pose point4Start = poseFactory.of(133.0302, 134.2279, 90);
    private final Pose point4 = poseFactory.of(58.6757, 133.2603, 90);
    private final Pose point4Control1 = poseFactory.of(98.6326, 104.4809, 0);
    private final Pose point5Start = poseFactory.of(58.6757, 133.2603, 90);
    private final Pose point5 = poseFactory.of(12.047, 119.8661, 0);
    private final Pose point5Control1 = poseFactory.of(68.7842, 108.5413, 0);

    public Path redFlowerStart() {
        return Paths.curve(start, redFlowerStartControl1, redFlowerStart).linear(start, redFlowerStart);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2Control2, point2Control3, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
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

    private Command intakeOn() {
        return instant(() -> intake.setPower(INTAKE_IN_POWER));
    }

    private Command intakeOff() {
        return instant(() -> {
            halfwayArmed = false;
            intake.setPower(0);
        });
    }

    private Command autoRoutine() {
        return sequential(
                shoot(),

                armIntakeHalfway(start, redFlowerStart),   // intake starts halfway on path 1
                follow(follower, redFlowerStart()),
                waitMs(2000),                              // intake keeps spinning during the hold
                intakeOff(),

                jostleOn(),
                follow(follower, path2()),
                jostleOff(),

                shoot(),

                armIntakeHalfway(point3Start, point3),     // intake starts halfway on path 3
                follow(follower, path3()),
                waitMs(2000),                              // intake keeps spinning during the hold
                intakeOff(),

                jostleOn(),
                follow(follower, path4()),
                jostleOff(),

                shoot(),

                follow(follower, path5())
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

        updateHalfwayIntake();

        updateJostle();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Shooter vel", shooter.getVelocity());
        telemetry.addData("Follower mode", follower.mode());

        telemetry.update();
    }

    @Override
    public void stop() {
        jostleActive = false;
        shooter.setVelocity(0);
        intake.setPower(0);
    }
}