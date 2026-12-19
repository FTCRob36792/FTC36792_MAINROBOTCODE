package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.commands.Commands.waitMs;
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

@Autonomous(name = "Wallahi")
public class WallahiAuto extends OpMode {

    // ---------------- Shooter settings (same as TeleOp) ----------------
    private static final double SHOOTER_VELOCITY_TPS = 1800.0;
    private static final double SHOOTER_VELOCITY_TOLERANCE_TPS = 50.0;
    private static final double PIDF_P = 100.0, PIDF_I = 0.0, PIDF_D = 0.0, PIDF_F = 15.0;
    private static final long FEED_MS = 2500;
    private static final double INTAKE_IN_POWER = 0.7;
    private static final double INTAKE_AGITATE_OUT_POWER = 0.5;
    private static final int INTAKE_AGITATE_OUT_TICKS = 36;
    private static final long INTAKE_AGITATE_OUT_TIMEOUT_MS = 150;
    // Gate servos: TeleOp pos1 = 0 deg, pos2 = 120 deg of 0-180, right servo reversed
    private static final double GATE_LEFT_CLOSED = 0.0;
    private static final double GATE_LEFT_OPEN = 120.0 / 180.0;
    private static final double GATE_RIGHT_CLOSED = 1.0 - GATE_LEFT_CLOSED;
    private static final double GATE_RIGHT_OPEN = 1.0 - GATE_LEFT_OPEN;

    // ---------------- Hardware ----------------
    private Follower follower;
    private DcMotorEx shooter;
    private DcMotor intake;
    private Servo gateLeft, gateRight;

    private long agitateStartMs;
    private int agitateStartTicks;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(57.8733, 8.1203, 270);
    private final Pose redFlowerStart = poseFactory.of(7.6735, 15.679, 270);
    private final Pose point2Start = poseFactory.of(7.6735, 15.679, 270);
    private final Pose point2 = poseFactory.of(8.2771, 9.2506, 270);
    private final Pose point3Start = poseFactory.of(8.2771, 9.2506, 270);
    private final Pose point3 = poseFactory.of(60.2119, 32.5505, 90);
    private final Pose point3Control1 = poseFactory.of(29.4392, 32.9576, 0);
    private final Pose point3Control2 = poseFactory.of(41.3711, 20.6634, 0);
    private final Pose point4Start = poseFactory.of(60.2119, 32.5505, 90);
    private final Pose point4 = poseFactory.of(63.3638, 134.6563, 90);
    private final Pose point4Control1 = poseFactory.of(62.8085, 107.9856, 0);
    private final Pose point5Start = poseFactory.of(63.3638, 134.6563, 90);
    private final Pose point5 = poseFactory.of(17.877, 120.1171, 0);
    private final Pose point5Control1 = poseFactory.of(65.7146, 112.1658, 0);

    public Path redFlowerStart() {
        return Paths.line(start, redFlowerStart).linear(start, redFlowerStart);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3Control2, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }



    /* ==================== SHOOT COMMANDS ==================== */

    /** First shot: spin up, wait for velocity, then fire immediately. NO intake. */
    private Command shoot() {
        return sequential(
                instant(() -> shooter.setVelocity(SHOOTER_VELOCITY_TPS)),
                waitUntil(() -> Math.abs(shooter.getVelocity() - SHOOTER_VELOCITY_TPS)
                        <= SHOOTER_VELOCITY_TOLERANCE_TPS),
                instant(() -> {
                    gateLeft.setPosition(GATE_LEFT_OPEN);
                    gateRight.setPosition(GATE_RIGHT_OPEN);
                    // intake intentionally NOT activated
                }),
                waitMs(FEED_MS),
                instant(() -> {
                    gateLeft.setPosition(GATE_LEFT_CLOSED);
                    gateRight.setPosition(GATE_RIGHT_CLOSED);
                    intake.setPower(0); // ensure intake stays off
                    shooter.setVelocity(0);
                })
        );
    }

    /** Final shot: spin up, wait for velocity, then fire. NO intake. */
    private Command shootFinal() {
        return sequential(
                instant(() -> shooter.setVelocity(SHOOTER_VELOCITY_TPS)),
                waitUntil(() -> Math.abs(shooter.getVelocity() - SHOOTER_VELOCITY_TPS)
                        <= SHOOTER_VELOCITY_TOLERANCE_TPS),
                instant(() -> {
                    gateLeft.setPosition(GATE_LEFT_OPEN);
                    gateRight.setPosition(GATE_RIGHT_OPEN);
                    // intake intentionally NOT activated
                }),
                waitMs(FEED_MS),
                instant(() -> {
                    gateLeft.setPosition(GATE_LEFT_CLOSED);
                    gateRight.setPosition(GATE_RIGHT_CLOSED);
                    shooter.setVelocity(0);
                })
        );
    }

    private Command agitateIntake() {
        return sequential(
                instant(() -> {
                    agitateStartMs = System.currentTimeMillis();
                    agitateStartTicks = intake.getCurrentPosition();
                    intake.setPower(-INTAKE_AGITATE_OUT_POWER);
                }),
                waitUntil(() ->
                        agitateStartTicks - intake.getCurrentPosition() >= INTAKE_AGITATE_OUT_TICKS
                                || System.currentTimeMillis() - agitateStartMs >= INTAKE_AGITATE_OUT_TIMEOUT_MS),
                instant(() -> intake.setPower(INTAKE_IN_POWER))
        );
    }

    /* ==================== AUTONOMOUS ROUTINE ==================== */

    private Command autoRoutine() {
        return sequential(
                // 1. Shoot first (no intake)
                shoot(),

                // 2. Follow the first path (no intake)
                follow(follower, redFlowerStart()),

                // 3. Turn on intake for Path 2
                instant(() -> intake.setPower(INTAKE_IN_POWER)),

                // 4. Follow Path 2 with intake running
                follow(follower, path2()),

                // 5. End of Path 2: keep intaking for 2 seconds without moving
                waitMs(4000),

                // 6. Stop intake — it stays off for the rest of auto
                instant(() -> intake.setPower(0)),

                // 7. Follow Path 3 (no intake)
                follow(follower, path3()),

                // 8. Follow Path 4 to the end (no intake)
                follow(follower, path4()),

                agitateIntake(),
                waitMs(1000),
                agitateIntake(),
                waitMs(1000),
                agitateIntake(),
                waitMs(1000),

                instant(() -> intake.setPower(0)),


                // 9. Final shoot: reach velocity and shoot, intake remains off
                shootFinal(),

                follow(follower, path5())
        );
    }

    /* ==================== OPMODE LIFECYCLE ==================== */

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotor.Direction.FORWARD);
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
        telemetry.addData("Intake power", intake.getPower());
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.setVelocity(0);
        intake.setPower(0);
    }
}
