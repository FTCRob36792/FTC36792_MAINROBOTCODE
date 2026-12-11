package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;
import java.util.Locale;

/**
 * Roberta DEV — FSM Superstructure TeleOp
 * Non-blocking Finite State Machine for intake, shooter, and feeder mechanisms.
 */
@TeleOp(name = "TEST FINITE STATE", group = "Tele-Op")
public class SuperSubsystem_TEST extends LinearOpMode {

    @com.acmerobotics.dashboard.config.Config
    public static class Config {
        // =====================================================================
        // 1. SHOOTER & FEEDER SUBSYSTEM
        // =====================================================================
        public static boolean SHOOTER_ENABLED = true;
        public static boolean REVERSE_SHOOTER = false;
        public static boolean SHOOTER_DISTANCE_CONTROL_ENABLED = false;
        public static double SHOOTER_MANUAL_VELOCITY = 1800.0;
        public static long SHOOTER_RAMP_UP_MS = 0;

        public static boolean FLOWER_AGITATE_ENABLED = false;

        public static double SHOOTER_DISTANCE_1_IN = 45.0;
        public static double SHOOTER_VELOCITY_1_TPS = 1650.0;
        public static double SHOOTER_DISTANCE_2_IN = 55.0;
        public static double SHOOTER_VELOCITY_2_TPS = 1800.0;
        public static double SHOOTER_DISTANCE_3_IN = 65.0;
        public static double SHOOTER_VELOCITY_3_TPS = 2000.0;

        public static long SHOOTER_TAG_LOST_HOLD_MS = 750;

        public static double SHOOTER_PIDF_P = 100.0;
        public static double SHOOTER_PIDF_I = 0.0;
        public static double SHOOTER_PIDF_D = 0.0;
        public static double SHOOTER_PIDF_F = 15.0;

        public static boolean SERVO_ENABLED = true;
        public static boolean REVERSE_SERVO = false;
        public static double SERVO_ANGLE_POS1_DEG = 0.0;
        public static double SERVO_ANGLE_POS2_DEG = 120.0;
        public static double SERVO_ANGLE_MIN_DEG = 0.0;
        public static double SERVO_ANGLE_MAX_DEG = 180.0;
        public static double SERVO_SPEED_DEG_PER_SEC = 0.0;
        public static double SERVO_RAMP_ACCEL_DEG_SEC2 = 0.0;
        public static double SERVO_RAMP_DECEL_DISTANCE_DEG = 0.0;
        public static boolean SERVO_AUTO_TIMER_ENABLED = true;
        public static long SERVO_TIMER_HOLD_MS = 2500;
        public static boolean REVERSE_RIGHT_SERVO = true;

        // =====================================================================
        // 1B. FLOWER SERVO
        // =====================================================================
        public static boolean FLOWER_ENABLED = true;
        public static int FLOWER_START_PRESET = 1;

        public static double FLOWER_POSITION_1 = 0.35;
        public static double FLOWER_POSITION_2 = 0.0;
        public static double FLOWER_POSITION_3 = 0.07;

        public static double FLOWER_MIN_POSITION = 0.00;
        public static double FLOWER_MAX_POSITION = 1.00;
        public static boolean FLOWER_REVERSE = false;

        public static double FLOWER_MAX_SPEED_PER_SEC = 0.0;
        public static double FLOWER_ACCEL_PER_SEC2 = 0.0;
        public static double FLOWER_DECEL_DISTANCE = 0.0;

        public static double FLOWER_TARGET_TOLERANCE = 0.001;
        public static double FLOWER_WRITE_DEADBAND = 0.001;

        // =====================================================================
        // 2. INTAKE SUBSYSTEM
        // =====================================================================
        public static boolean REVERSE_INTAKE = false;
        public static double INTAKE_IN_POWER = 0.7;
        public static double INTAKE_OUT_POWER = 0.9;
        public static double TRIGGER_THRESHOLD = 0.1;

        public static boolean INTAKE_AGITATE_ENABLED = true;
        public static int INTAKE_AGITATE_OUT_TICKS = 36;
        public static double INTAKE_AGITATE_OUT_POWER = 0.5;
        public static long INTAKE_AGITATE_OUT_TIMEOUT_MS = 150;

        // =====================================================================
        // 2B. POSITION + HEADING HOLD
        // =====================================================================
        public static boolean HOLD_ENABLED = false;
        public static boolean HOLD_POSITION_ENABLED = true;
        public static boolean HOLD_HEADING_ENABLED = true;

        public static double HOLD_SETTLE_SPEED_IPS = 2.0;
        public static double HOLD_SETTLE_TURN_DPS = 10.0;
        public static long HOLD_SETTLE_STILL_MS = 80;
        public static long HOLD_SETTLE_TIMEOUT_MS = 600;

        public static double HOLD_AGGRESSION = 1.0;
        public static double HOLD_POSITION_KP = 0.12;
        public static double HOLD_VELOCITY_KD = 0.015;
        public static double HOLD_MAX_POWER = 0.60;
        public static double HOLD_MIN_POWER = 0.08;
        public static double HOLD_STRAFE_MULTIPLIER = 1.1;
        public static double HOLD_POSITION_TOLERANCE_IN = 0.4;
        public static double HOLD_VELOCITY_TOLERANCE_IPS = 1.0;
        public static double HOLD_VELOCITY_FILTER_ALPHA = 0.35;

        public static double HOLD_HEADING_KP = 0.020;
        public static double HOLD_HEADING_KD = 0.0025;
        public static double HOLD_HEADING_MAX_TURN = 0.50;
        public static double HOLD_HEADING_MIN_TURN = 0.06;
        public static double HOLD_HEADING_TOLERANCE_DEG = 1.0;

        public static boolean HOLD_REVERSE_FORWARD = false;
        public static boolean HOLD_REVERSE_STRAFE = false;
        public static boolean HOLD_HEADING_REVERSE = false;

        public static double HOLD_GIVE_UP_DISTANCE_IN = 24.0;
        public static boolean HOLD_DEBUG_TELEMETRY = true;

        // =====================================================================
        // 3. LIMELIGHT PIPELINES + TAG ALIGNMENT
        // =====================================================================
        public static int RED_PIPELINE = 0;
        public static int BLUE_PIPELINE = 1;
        public static long LIMELIGHT_MAX_RESULT_AGE_MS = 500;

        public static boolean ALIGN_ENABLED = true;
        public static double ALIGN_I_MAX = 0.3;
        public static double ALIGN_KP = 0.015;
        public static double ALIGN_KI = 0.0;
        public static double ALIGN_KD = 0.001;
        public static double ALIGN_MIN_TURN = 0.08;
        public static double ALIGN_MAX_TURN = 0.40;
        public static double ALIGN_TOLERANCE_DEG = 1.5;
        public static boolean ALIGN_INVERT_TX = false;

        // =====================================================================
        // 4. DRIVETRAIN & FIELD-CENTRIC DRIVING
        // =====================================================================
        public static boolean FIELD_CENTRIC = true;
        public static double STICK_DEADZONE = 0.05;
        public static boolean REVERSE_HEADING = false;
        public static boolean REVERSE_STRAFE_STICK = false;
        public static boolean INVERT_FORWARD = false;
        public static boolean REVERSE_DRIVE_FORWARD = false;
        public static boolean REVERSE_DRIVE_TURN = false;
        public static boolean REVERSE_FRONT_LEFT = true;
        public static boolean REVERSE_FRONT_RIGHT = false;
        public static boolean REVERSE_BACK_LEFT = true;
        public static boolean REVERSE_BACK_RIGHT = false;

        // =====================================================================
        // 5. MATCH SETUP & INITIAL ROBOT POSE
        // =====================================================================
        public static boolean RED_ALLIANCE = true;
        public static double START_X_IN = 0.0;
        public static double START_Y_IN = 0.0;
        public static double START_HEADING_DEG = 0.0;

        // =====================================================================
        // 6. PINPOINT ODOMETRY & MISC HARDWARE
        // =====================================================================
        public static double PINPOINT_X_POD_OFFSET_IN = -0.8373453485684133;
        public static double PINPOINT_Y_POD_OFFSET_IN = 137.908676027313;
        public static boolean REVERSE_X_ENCODER = true;
        public static boolean REVERSE_Y_ENCODER = true;
        public static double RGB_LIGHT_POSITION = 0.555;
        public static long ALLIANCE_SHOW_DURATION_MS = 2000;

        // =====================================================================
        // 6B. STATUS LIGHT TIMING
        // =====================================================================
        public static long INIT_ON_MS = 1000;
        public static long INIT_OFF_MS = 250;
        public static long TELEOP_ON_MS = 750;
        public static long TELEOP_OFF_MS = 250;
        public static long READY_ON_MS = 500;
        public static long READY_OFF_MS = 200;
        public static double SHOOTER_READY_TOLERANCE_TPS = 50.0;

        public static boolean PARK_WARNING_ENABLED = false;
        public static double END_GAME_PARK_WARNING_SEC = 5.0;
        public static long PARK_ON_MS = 70;
        public static long PARK_OFF_MS = 0;

        // =====================================================================
        // 7. HARDWARE CONFIGURATION NAMES
        // =====================================================================
        public static String FRONT_LEFT_NAME = "front_left";
        public static String FRONT_RIGHT_NAME = "back_right";
        public static String BACK_LEFT_NAME = "back_left";
        public static String BACK_RIGHT_NAME = "front_right";

        public static String INTAKE_NAME = "intake";
        public static String SHOOTER_NAME = "shooter";
        public static String GATE_LEFT_NAME = "GateLeft";
        public static String GATE_RIGHT_NAME = "GateRight";
        public static String FLOWER_SERVO_NAME = "flower";
        public static String SERVO_NAME = "servo";

        public static String PINPOINT_NAME = "pinpoint";
        public static String LIMELIGHT_NAME = "limelight";
        public static String RGB_LIGHT_NAME = "rgb_light";
    }

    // =====================================================================
    // STATE MACHINE
    // =====================================================================
    private enum WantedState {
        IDLE,
        INTAKING,
        PREPPING_SHOT,
        SCORING,
        EJECTING,
        AGITATING,
        FLOWER_POS_1,
        FLOWER_POS_2,
        FLOWER_POS_3,
        GATE_POS_1,
        GATE_POS_2
    }

    private WantedState wantedState = WantedState.IDLE;
    private WantedState previousWantedState = WantedState.IDLE;

    // =====================================================================
    // HARDWARE DEVICES
    // =====================================================================
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor intake;
    private DcMotorEx shooter;
    private Servo gateLeft, gateRight;
    private Servo flowerServo;
    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;
    private VoltageSensor batteryVoltageSensor;
    private Servo rgbLight;
    private double lastRgbPosition = -1.0;

    // ---------- Motor & Actuator Caching ----------
    private double lastGateLeftPos = -999;
    private double lastGateRightPos = -999;
    private double lastIntakePower = -999;

    // ---------- Tuneable Servo State ----------
    private double targetServoAngleDeg = 0.0;
    private double currentServoAngleDeg = 0.0;
    private double currentServoVelocityDegPerSec = 0.0;
    private long lastServoUpdateMs = 0;
    private boolean servoStatePos1 = true;

    // ---------- Tuneable Servo Timer State ----------
    private long servoPos2StartMs = 0;
    private boolean servoTimerActive = false;

    // ---------- Three-position Flower Servo State ----------
    private int flowerPreset = 1;
    private double flowerTargetPosition = 0.15;
    private double flowerCurrentPosition = 0.15;
    private double flowerCurrentSpeed = 0.0;
    private double lastFlowerServoOutput = Double.NaN;
    private long lastFlowerUpdateMs = 0L;
    private int lastFlowerMoveDirection = 0;

    // ---------- Tuneable Shooter Ramping & Distance State ----------
    private long shooterRampStartMs = 0;
    private double currentShooterVelocity = 0.0;
    private double shooterGoalVelocity = 0.0;
    private double latestTargetDistanceIn = 0.0;

    // ---------- Shooter tag-loss grace state ----------
    private String shooterTagState = "OFF";

    // ---------- Shooter PIDF change detection ----------
    private double lastPidfP = Double.NaN, lastPidfI = Double.NaN, lastPidfD = Double.NaN, lastPidfF = Double.NaN;

    // ---------- Battery Voltage Throttling ----------
    private double cachedBatteryVoltage = 12.0;
    private long lastVoltageReadMs = 0;

    // ---------- Reusable objects ----------
    private final TagView tagView = new TagView();
    private final DriveCommand driveCmd = new DriveCommand();

    // ---------- Drivetrain ownership ----------
    private enum DriveOwner { DRIVER, WHEEL_TEST, TAG_ALIGN, HOLD_SETTLE, POSITION_HOLD, STOPPED }
    private DriveOwner currentDriveOwner = DriveOwner.STOPPED;

    private double lastAppliedFL = 0.0;
    private double lastAppliedFR = 0.0;
    private double lastAppliedBL = 0.0;
    private double lastAppliedBR = 0.0;

    // ---------- OpMode State Variables ----------
    private boolean previousB = false;
    private boolean rumbling = false;
    private boolean previousDpadRight = false;
    private boolean previousInitX = false;
    private boolean previousDpadLeft = false;
    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;
    private boolean previousLeftBumper = false;
    private double previousLeftTrigger = 0.0;
    private double previousRightTrigger = 0.0;

    private double fieldHeadingOffsetDeg = 0.0;
    private String assistStatus = "READY";

    // ---------- Position / heading hold state ----------
    private enum HoldPhase { OFF, SETTLING, HOLDING }
    private HoldPhase holdPhase = HoldPhase.OFF;
    private long holdSettleStartNs = 0L;
    private long holdStillSinceNs = 0L;
    private int holdGiveUpCount = 0;
    private String holdStatus = "ARMED - WAITING FOR NEUTRAL STICKS";

    private long holdLastPoseNs = 0L;
    private double holdLastXIn = 0.0, holdLastYIn = 0.0, holdLastHeadingDeg = 0.0;
    private double holdVelXIps = 0.0, holdVelYIps = 0.0, holdHeadingRateDps = 0.0;

    private double holdTargetXIn = 0.0, holdTargetYIn = 0.0, holdTargetHeadingDeg = 0.0;
    private double holdErrXIn = 0.0, holdErrYIn = 0.0, holdErrHeadingDeg = 0.0;
    private double holdCmdForward = 0.0, holdCmdStrafeRight = 0.0, holdCmdTurn = 0.0;

    private double lastXOffset = Double.NaN, lastYOffset = Double.NaN;
    private boolean lastXEncoderRev = false, lastYEncoderRev = false;

    // ---------- Limelight pipeline switching ----------
    private int activeLimelightPipeline = -1;
    private int attemptedPipeline = -1;
    private long attemptedPipelineMs = 0L;

    // ---------- Tag align (tx PID) state ----------
    private double alignIntegral = 0.0;
    private double alignDerivative = 0.0;
    private double alignLastTxDeg = 0.0;
    private double alignLastFrameStamp = 0.0;
    private long alignLastFrameNs = 0L;
    private long alignLastLoopNs = 0L;
    private double alignTurnCmd = 0.0;
    private String alignStatus = "OFF";

    private long statusHoldUntilMs = 0;
    private String tagDebug = "";

    private boolean lockedRed = true;
    private boolean lastInitRedAlliance = true;
    private long allianceShowStartMs = 0;

    // ---------- Pinpoint IMU calibration (non-blocking) ----------
    private boolean imuCalibrating = false;
    private long imuCalibrationStartMs = 0;

    // ---------- Intake agitate state (FSM) ----------
    private long agitateStartMs = 0L;
    private int agitateStartTicks = 0;
    private boolean agitateOutDone = false;

    // ---------- FSM target outputs ----------
    private double intakeTargetPower = 0.0;
    private double shooterTargetVelocity = 0.0;
    private boolean gateTargetPos2 = false;
    private int flowerTargetPreset = 1;

    // ---------- Telemetry throttling ----------
    private long lastFastTeleMs = 0;
    private long lastSlowTeleMs = 0;
    private static final long FAST_TELE_PERIOD_MS = 20;
    private static final long SLOW_TELE_PERIOD_MS = 50;

    // ---------- Deterministic loop ----------
    private static final long TARGET_LOOP_MS = 20;

    /** Robot heading in degrees (counter-clockwise positive), flipped if REVERSE_HEADING is on. */
    private double headingDeg() {
        if (pinpoint == null) return 0.0;
        double h = pinpoint.getHeading(AngleUnit.DEGREES);
        return Config.REVERSE_HEADING ? -h : h;
    }

    @Override
    public void runOpMode() {
        Config.FIELD_CENTRIC = true;
        initializeHardware();
        configurePinpoint();

        lastInitRedAlliance = Config.RED_ALLIANCE;
        allianceShowStartMs = System.currentTimeMillis();

        if (limelight != null) {
            limelight.setPollRateHz(100);
            updateLimelightPipeline(Config.RED_ALLIANCE, System.currentTimeMillis());
            limelight.start();
        }

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);

        fieldHeadingOffsetDeg = Config.START_HEADING_DEG;

        // ---------- INIT LOOP (non-blocking) ----------
        while (!isStarted() && !isStopRequested()) {
            long now = System.currentTimeMillis();
            if (gamepad1.x && !previousInitX) {
                Config.RED_ALLIANCE = !Config.RED_ALLIANCE;
            }
            previousInitX = gamepad1.x;
            previousB = gamepad1.b;
            previousDpadUp = gamepad1.dpad_up;
            previousDpadDown = gamepad1.dpad_down;

            if (gamepad1.dpad_left && !previousDpadLeft) {
                Config.FIELD_CENTRIC = !Config.FIELD_CENTRIC;
            }
            previousDpadLeft = gamepad1.dpad_left;

            if (Config.RED_ALLIANCE != lastInitRedAlliance) {
                lastInitRedAlliance = Config.RED_ALLIANCE;
                allianceShowStartMs = now;
            }

            // Non-blocking IMU calibration wait
            if (imuCalibrating && now - imuCalibrationStartMs >= 400) {
                imuCalibrating = false;
                if (pinpoint != null) pinpoint.update();
            }

            updatePinpointConfigIfNeeded();
            updateLimelightPipeline(Config.RED_ALLIANCE, now);
            updateShooterPidfIfNeeded();
            updateInitIndicatorLight(now);
            updateCustomServo(now);
            updateFlowerServo(now);
            if (pinpoint != null && !imuCalibrating) {
                pinpoint.update();
            }

            updateInitTelemetry();
            idle();
        }

        // Lock field-centric zero once at end of INIT.
        if (pinpoint != null) {
            pinpoint.update();
            fieldHeadingOffsetDeg = headingDeg();
        } else {
            fieldHeadingOffsetDeg = Config.START_HEADING_DEG;
        }

        lockedRed = Config.RED_ALLIANCE;
        updateLimelightPipeline(lockedRed, System.currentTimeMillis());

        syncButtonStates();
        previousDpadRight = gamepad1.dpad_right;
        previousLeftBumper = gamepad1.left_bumper;
        previousLeftTrigger = gamepad1.left_trigger;
        previousRightTrigger = gamepad1.right_trigger;

        long teleOpStartMs = System.currentTimeMillis();

        // ---------- MAIN LOOP ----------
        while (opModeIsActive()) {
            long now = System.currentTimeMillis();

            updatePinpointConfigIfNeeded();
            updateLimelightPipeline(lockedRed, now);
            updateShooterPidfIfNeeded();

            double robotX = 0.0, robotY = 0.0, robotHeadingDeg = 0.0;
            if (pinpoint != null) {
                pinpoint.update();
                robotX = pinpoint.getPosX(DistanceUnit.INCH);
                robotY = pinpoint.getPosY(DistanceUnit.INCH);
                robotHeadingDeg = headingDeg();
                updateHoldMotionEstimate();
            }

            handleButtons(now);

            // Conditional Limelight read
            boolean needsLimelight = (Config.ALIGN_ENABLED && gamepad1.right_bumper)
                    || (Config.SHOOTER_DISTANCE_CONTROL_ENABLED && gamepad1.right_trigger > Config.TRIGGER_THRESHOLD)
                    || wantedState == WantedState.PREPPING_SHOT
                    || wantedState == WantedState.SCORING;
            boolean tagVisible = false;
            if (needsLimelight) {
                tagVisible = readLimelight();
            } else {
                tagView.invalidate();
                tagDebug = "LIMELIGHT IDLE";
                latestTargetDistanceIn = 0.0;
            }

            // Central superstructure FSM — commands all mechanisms simultaneously
            updateSuperstructure(now, tagVisible ? tagView : null);

            updateShooterRumble();

            double matchTimeRemainingSec = 120.0 - ((now - teleOpStartMs) / 1000.0);
            updateTeleOpIndicatorLight(now, matchTimeRemainingSec);

            DriveCommand command = updateDriveControl(robotX, robotY, robotHeadingDeg, tagVisible ? tagView : null);
            currentDriveOwner = command.owner;
            applyDriveCommand(command);

            // ---------- Throttled telemetry ----------
            if (now - lastFastTeleMs >= FAST_TELE_PERIOD_MS) {
                updateFastTelemetry(robotX, robotY, robotHeadingDeg, tagVisible ? tagView : null);
                lastFastTeleMs = now;
            }
            if (now - lastSlowTeleMs >= SLOW_TELE_PERIOD_MS) {
                updateSlowTelemetry(robotX, robotY, robotHeadingDeg, tagVisible ? tagView : null);
                lastSlowTeleMs = now;
            }
            telemetry.update();

            idle();
        }

        // ---------- SHUTDOWN ----------
        gamepad1.stopRumble();
        stopDrive();
        if (intake != null) intake.setPower(0.0);
        if (shooter != null) shooter.setPower(0.0);
        if (limelight != null) limelight.stop();
    }

    // =====================================================================
    // STATE MACHINE INPUTS & UPDATE
    // =====================================================================

    private void syncButtonStates() {
        previousB = gamepad1.b;
        previousDpadUp = gamepad1.dpad_up;
        previousDpadDown = gamepad1.dpad_down;
        previousDpadLeft = gamepad1.dpad_left;
        previousLeftBumper = gamepad1.left_bumper;
        previousLeftTrigger = gamepad1.left_trigger;
        previousRightTrigger = gamepad1.right_trigger;
    }

    /**
     * Gamepad inputs only request state changes. They never set motor/servo powers directly.
     */
    private void handleButtons(long now) {
        boolean leftTriggerHeld = gamepad1.left_trigger > Config.TRIGGER_THRESHOLD;
        boolean rightTriggerHeld = gamepad1.right_trigger > Config.TRIGGER_THRESHOLD;
        boolean leftTriggerEdge = leftTriggerHeld && previousLeftTrigger <= Config.TRIGGER_THRESHOLD;
        boolean rightTriggerEdge = rightTriggerHeld && previousRightTrigger <= Config.TRIGGER_THRESHOLD;
        boolean leftBumperEdge = gamepad1.left_bumper && !previousLeftBumper;
        boolean bEdge = gamepad1.b && !previousB;
        boolean dpadUpEdge = gamepad1.dpad_up && !previousDpadUp;
        boolean dpadDownEdge = gamepad1.dpad_down && !previousDpadDown;
        boolean dpadRightEdge = gamepad1.dpad_right && !previousDpadRight;
        boolean xEdge = gamepad1.x && !previousInitX; // reuse previousInitX? no, use dedicated
        boolean xPressed = gamepad1.x; // tracked below

        // From IDLE, buttons request new mechanism states.
        if (wantedState == WantedState.IDLE) {
            if (gamepad1.a && tagView.valid && isTagAligned()) {
                wantedState = WantedState.SCORING;
            } else if (rightTriggerEdge) {
                wantedState = WantedState.PREPPING_SHOT;
            } else if (leftBumperEdge) {
                wantedState = WantedState.EJECTING;
            } else if (leftTriggerEdge) {
                wantedState = WantedState.INTAKING;
            } else if (bEdge) {
                wantedState = WantedState.AGITATING;
            } else if (dpadUpEdge) {
                wantedState = WantedState.FLOWER_POS_1;
            } else if (dpadDownEdge) {
                wantedState = WantedState.FLOWER_POS_2;
            } else if (dpadRightEdge) {
                wantedState = WantedState.FLOWER_POS_3;
            } else if (gamepad1.x) {
                wantedState = gateTargetPos2 ? WantedState.GATE_POS_1 : WantedState.GATE_POS_2;
            } else if (gamepad1.y || gamepad1.options || gamepad1.back) {
                if (pinpoint != null) fieldHeadingOffsetDeg = headingDeg();
                assistStatus = "HEADING RE-ZEROED";
                statusHoldUntilMs = now + 1500;
            } else if (gamepad1.dpad_left && !previousDpadLeft) {
                Config.FIELD_CENTRIC = !Config.FIELD_CENTRIC;
                assistStatus = Config.FIELD_CENTRIC ? "FIELD-CENTRIC ON" : "ROBOT-CENTRIC ON";
            }
        }

        // --- State exits driven by input release ---
        switch (wantedState) {
            case INTAKING:
                if (gamepad1.left_trigger <= Config.TRIGGER_THRESHOLD) {
                    wantedState = WantedState.IDLE;
                } else if (gamepad1.left_bumper) {
                    wantedState = WantedState.EJECTING;
                }
                break;
            case PREPPING_SHOT:
                if (!rightTriggerHeld) wantedState = WantedState.IDLE;
                break;
            case SCORING:
                if (!rightTriggerHeld) wantedState = WantedState.IDLE;
                else if (gamepad1.left_bumper) wantedState = WantedState.EJECTING;
                break;
            case EJECTING:
                if (!gamepad1.left_bumper) wantedState = WantedState.IDLE;
                break;
            default:
                break;
        }

        previousB = gamepad1.b;
        previousDpadUp = gamepad1.dpad_up;
        previousDpadDown = gamepad1.dpad_down;
        previousDpadLeft = gamepad1.dpad_left;
        previousLeftBumper = gamepad1.left_bumper;
        previousLeftTrigger = gamepad1.left_trigger;
        previousRightTrigger = gamepad1.right_trigger;
    }

    /**
     * Central superstructure update. Runs once per loop.
     * Commands intake, shooter, feeder gate, and flower servo simultaneously.
     */
    private void updateSuperstructure(long now, TagView tag) {
        // Entry actions
        if (wantedState != previousWantedState) {
            switch (wantedState) {
                case PREPPING_SHOT:
                    shooterRampStartMs = now;
                    break;
                case AGITATING:
                    agitateStartMs = now;
                    agitateStartTicks = intake != null ? intake.getCurrentPosition() : 0;
                    agitateOutDone = false;
                    break;
            }
            previousWantedState = wantedState;
        }

        // Default outputs
        intakeTargetPower = 0.0;
        shooterTargetVelocity = 0.0;
        gateTargetPos2 = false;
        flowerTargetPreset = 1;

        // State commands + sensor-driven auto transitions
        switch (wantedState) {
            case IDLE:
                break;

            case INTAKING:
                intakeTargetPower = Config.INTAKE_IN_POWER;
                break;

            case PREPPING_SHOT:
                shooterTargetVelocity = getTargetShooterVelocity(tag);
                if (isShooterUpToSpeed()) {
                    wantedState = WantedState.SCORING;
                }
                break;

            case SCORING:
                shooterTargetVelocity = getTargetShooterVelocity(tag);
                gateTargetPos2 = true;
                break;

            case EJECTING:
                intakeTargetPower = -Config.INTAKE_OUT_POWER;
                gateTargetPos2 = true;
                break;

            case AGITATING:
                intakeTargetPower = computeAgitatePower(now);
                if (agitateSequenceComplete(now)) {
                    wantedState = WantedState.IDLE;
                }
                break;

            case FLOWER_POS_1:
                flowerTargetPreset = 1;
                wantedState = WantedState.IDLE;
                break;
            case FLOWER_POS_2:
                flowerTargetPreset = 2;
                wantedState = WantedState.IDLE;
                break;
            case FLOWER_POS_3:
                flowerTargetPreset = 3;
                wantedState = WantedState.IDLE;
                break;

            case GATE_POS_1:
                gateTargetPos2 = false;
                wantedState = WantedState.IDLE;
                break;
            case GATE_POS_2:
                gateTargetPos2 = true;
                wantedState = WantedState.IDLE;
                break;
        }

        // Apply all mechanisms simultaneously
        runIntake(intakeTargetPower);
        runShooter(now, shooterTargetVelocity);
        setGateTarget(gateTargetPos2, now);
        setFlowerPreset(flowerTargetPreset);
        updateFlowerServo(now);
    }

    private double getTargetShooterVelocity(TagView tag) {
        if (!Config.SHOOTER_DISTANCE_CONTROL_ENABLED) {
            return Math.max(0.0, Config.SHOOTER_MANUAL_VELOCITY);
        }
        if (tag != null && tag.valid && Double.isFinite(tag.distanceIn) && tag.distanceIn > 0.0) {
            return getShooterVelocityForDistance(tag.distanceIn);
        }
        return 0.0;
    }

    private double computeAgitatePower(long now) {
        if (intake == null) return 0.0;
        if (agitateStartMs == 0L) {
            agitateStartMs = now;
            agitateStartTicks = intake.getCurrentPosition();
            agitateOutDone = false;
        }
        if (!agitateOutDone) {
            agitateOutDone = agitateStartTicks - intake.getCurrentPosition() >= Config.INTAKE_AGITATE_OUT_TICKS
                    || now - agitateStartMs >= Config.INTAKE_AGITATE_OUT_TIMEOUT_MS;
        }
        return agitateOutDone ? Config.INTAKE_IN_POWER : -Config.INTAKE_AGITATE_OUT_POWER;
    }

    private boolean agitateSequenceComplete(long now) {
        return now - agitateStartMs >= Config.INTAKE_AGITATE_OUT_TIMEOUT_MS + 500;
    }

    private void setGateTarget(boolean pos2, long now) {
        boolean desiredPos1 = !pos2;
        if (desiredPos1 != servoStatePos1) {
            servoStatePos1 = desiredPos1;
            servoPos2StartMs = now;
            servoTimerActive = !servoStatePos1;
        }
    }

    private void setFlowerPreset(int preset) {
        flowerPreset = Math.max(1, Math.min(3, preset));
        flowerTargetPosition = getFlowerPresetOutputPosition(flowerPreset);
    }

    // =====================================================================
    // SETUP
    // =====================================================================

    private static final double COLOR_OFF_POS = 0.0;
    private static final double COLOR_RED_POS = 0.285;
    private static final double COLOR_ORANGE_POS = 0.333;
    private static final double COLOR_YELLOW_POS = 0.388;
    private static final double COLOR_GREEN_POS = 0.500;
    private static final double COLOR_BLUE_POS = 0.611;

    private static final double[] PARK_WARNING_COLORS = {
            COLOR_RED_POS, COLOR_ORANGE_POS, COLOR_YELLOW_POS, COLOR_GREEN_POS,
            0.555, 0.722, 1.000
    };

    private static long safeInterval(long ms) {
        return Math.max(1L, ms);
    }

    private static boolean isBlinkOn(long now, long onMs, long offMs) {
        if (offMs <= 0) return true;
        if (onMs <= 0) return false;
        return now % (onMs + offMs) < onMs;
    }

    private void setIndicatorLightPosition(double position) {
        if (rgbLight == null) return;
        double safePosition = clip(position, 0.0, 1.0);
        if (Math.abs(safePosition - lastRgbPosition) >= 0.0001) {
            rgbLight.setPosition(safePosition);
            lastRgbPosition = safePosition;
        }
    }

    private void blinkLight(long now, double color, long onMs, long offMs) {
        setIndicatorLightPosition(isBlinkOn(now, onMs, offMs) ? color : COLOR_OFF_POS);
    }

    private double idleColor() {
        return Config.RGB_LIGHT_POSITION > 0 ? Config.RGB_LIGHT_POSITION : COLOR_BLUE_POS;
    }

    private boolean isShooterUpToSpeed() {
        if (shooter == null || shooterGoalVelocity <= 0.0) return false;
        return Math.abs(shooter.getVelocity() - shooterGoalVelocity) <= Config.SHOOTER_READY_TOLERANCE_TPS;
    }

    private void updateShooterRumble() {
        boolean atSpeed = isShooterUpToSpeed();
        if (atSpeed && !rumbling) {
            gamepad1.rumble(1.0, 1.0, Gamepad.RUMBLE_DURATION_CONTINUOUS);
            rumbling = true;
        } else if (!atSpeed && rumbling) {
            gamepad1.stopRumble();
            rumbling = false;
        }
    }

    private boolean isGateUp() {
        return Config.SERVO_ENABLED && (gateLeft != null || gateRight != null) && !servoStatePos1;
    }

    private boolean isTagAligned() {
        return Config.ALIGN_ENABLED && gamepad1.a && alignStatus.equals("ALIGNED");
    }

    private void updateInitIndicatorLight(long now) {
        if (rgbLight == null) return;
        if (now - allianceShowStartMs < Config.ALLIANCE_SHOW_DURATION_MS) {
            setIndicatorLightPosition(Config.RED_ALLIANCE ? COLOR_RED_POS : COLOR_BLUE_POS);
        } else {
            setIndicatorLightPosition(idleColor());
        }
    }

    private void updateTeleOpIndicatorLight(long now, double matchTimeRemainingSec) {
        if (rgbLight == null) return;

        if (Config.PARK_WARNING_ENABLED && matchTimeRemainingSec <= Config.END_GAME_PARK_WARNING_SEC
                && matchTimeRemainingSec >= -10.0) {
            long cycleMs = safeInterval(Config.PARK_ON_MS + Config.PARK_OFF_MS);
            int colorIndex = (int) ((now / cycleMs) % PARK_WARNING_COLORS.length);
            blinkLight(now, PARK_WARNING_COLORS[colorIndex], Config.PARK_ON_MS, Config.PARK_OFF_MS);
            return;
        }

        if (isTagAligned()) {
            setIndicatorLightPosition(COLOR_GREEN_POS);
            return;
        }

        if (isGateUp()) {
            setIndicatorLightPosition(COLOR_GREEN_POS);
            return;
        }

        if (isShooterUpToSpeed()) {
            blinkLight(now, COLOR_GREEN_POS, Config.READY_ON_MS, Config.READY_OFF_MS);
            return;
        }

        blinkLight(now, idleColor(), Config.TELEOP_ON_MS, Config.TELEOP_OFF_MS);
    }

    private DcMotor getDriveMotor(String name) {
        try {
            DcMotor motor = hardwareMap.get(DcMotor.class, name);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            return motor;
        } catch (Exception e) {
            return null;
        }
    }

    private void initializeHardware() {
        frontLeft = getDriveMotor(Config.FRONT_LEFT_NAME);
        frontRight = getDriveMotor(Config.FRONT_RIGHT_NAME);
        backLeft = getDriveMotor(Config.BACK_LEFT_NAME);
        backRight = getDriveMotor(Config.BACK_RIGHT_NAME);

        try {
            rgbLight = hardwareMap.get(Servo.class, Config.RGB_LIGHT_NAME);
        } catch (Exception e) {
            rgbLight = null;
        }

        try {
            gateLeft = hardwareMap.get(Servo.class, Config.GATE_LEFT_NAME);
        } catch (Exception e1) {
            try {
                gateLeft = hardwareMap.get(Servo.class, "GateLeft");
            } catch (Exception e2) {
                try {
                    gateLeft = hardwareMap.get(Servo.class, Config.SERVO_NAME);
                } catch (Exception e3) {
                    gateLeft = null;
                }
            }
        }

        try {
            gateRight = hardwareMap.get(Servo.class, Config.GATE_RIGHT_NAME);
        } catch (Exception e1) {
            try {
                gateRight = hardwareMap.get(Servo.class, "GateRight");
            } catch (Exception e2) {
                try {
                    gateRight = hardwareMap.get(Servo.class, "Gate Right");
                } catch (Exception e3) {
                    gateRight = null;
                }
            }
        }

        targetServoAngleDeg = Config.SERVO_ANGLE_POS1_DEG;
        currentServoAngleDeg = Config.SERVO_ANGLE_POS1_DEG;
        currentServoVelocityDegPerSec = 0.0;
        servoStatePos1 = true;
        servoTimerActive = false;
        servoPos2StartMs = 0;
        lastServoUpdateMs = System.currentTimeMillis();

        if (Config.SERVO_ENABLED) {
            double range = Math.max(0.001, Config.SERVO_ANGLE_MAX_DEG - Config.SERVO_ANGLE_MIN_DEG);
            double normPos = (currentServoAngleDeg - Config.SERVO_ANGLE_MIN_DEG) / range;
            normPos = clip(normPos, 0.0, 1.0);
            if (Config.REVERSE_SERVO) normPos = 1.0 - normPos;

            double leftNormPos = normPos;
            double rightNormPos = Config.REVERSE_RIGHT_SERVO ? (1.0 - normPos) : normPos;

            if (gateLeft != null) {
                gateLeft.setPosition(leftNormPos);
                lastGateLeftPos = leftNormPos;
            }
            if (gateRight != null) {
                gateRight.setPosition(rightNormPos);
                lastGateRightPos = rightNormPos;
            }
        }

        try {
            flowerServo = hardwareMap.get(Servo.class, Config.FLOWER_SERVO_NAME);
            flowerPreset = Math.max(1, Math.min(3, Config.FLOWER_START_PRESET));
            flowerTargetPosition = getFlowerPresetOutputPosition(flowerPreset);
            flowerCurrentPosition = flowerTargetPosition;
            flowerCurrentSpeed = 0.0;
            lastFlowerMoveDirection = 0;
            lastFlowerUpdateMs = System.currentTimeMillis();
            if (Config.FLOWER_ENABLED) {
                flowerServo.setPosition(flowerCurrentPosition);
                lastFlowerServoOutput = flowerCurrentPosition;
            }
        } catch (Exception e) {
            flowerServo = null;
            lastFlowerServoOutput = Double.NaN;
        }

        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Config.PINPOINT_NAME);
        } catch (Exception e) {
            pinpoint = null;
        }

        try {
            limelight = hardwareMap.get(Limelight3A.class, Config.LIMELIGHT_NAME);
        } catch (Exception e) {
            limelight = null;
        }

        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            batteryVoltageSensor = sensor;
            break;
        }

        try {
            intake = hardwareMap.get(DcMotor.class, Config.INTAKE_NAME);
            intake.setDirection(Config.REVERSE_INTAKE ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        } catch (Exception e) {
            intake = null;
        }

        try {
            shooter = hardwareMap.get(DcMotorEx.class, Config.SHOOTER_NAME);
            shooter.setDirection(Config.REVERSE_SHOOTER ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            updateShooterPidfIfNeeded();
        } catch (Exception e) {
            shooter = null;
        }
    }

    private void updateShooterPidfIfNeeded() {
        if (shooter == null) return;
        if (Config.SHOOTER_PIDF_P != lastPidfP || Config.SHOOTER_PIDF_I != lastPidfI
                || Config.SHOOTER_PIDF_D != lastPidfD || Config.SHOOTER_PIDF_F != lastPidfF) {
            shooter.setVelocityPIDFCoefficients(
                    Config.SHOOTER_PIDF_P, Config.SHOOTER_PIDF_I,
                    Config.SHOOTER_PIDF_D, Config.SHOOTER_PIDF_F);
            lastPidfP = Config.SHOOTER_PIDF_P;
            lastPidfI = Config.SHOOTER_PIDF_I;
            lastPidfD = Config.SHOOTER_PIDF_D;
            lastPidfF = Config.SHOOTER_PIDF_F;
        }
    }

    private void configurePinpoint() {
        if (pinpoint == null) return;

        applyPinpointSettings();

        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, Config.START_X_IN, Config.START_Y_IN,
                AngleUnit.DEGREES, Config.START_HEADING_DEG));

        pinpoint.recalibrateIMU();
        imuCalibrationStartMs = System.currentTimeMillis();
        imuCalibrating = true;
    }

    private void applyPinpointSettings() {
        pinpoint.setOffsets(Config.PINPOINT_X_POD_OFFSET_IN, Config.PINPOINT_Y_POD_OFFSET_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                Config.REVERSE_X_ENCODER ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                Config.REVERSE_Y_ENCODER ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD);

        lastXOffset = Config.PINPOINT_X_POD_OFFSET_IN;
        lastYOffset = Config.PINPOINT_Y_POD_OFFSET_IN;
        lastXEncoderRev = Config.REVERSE_X_ENCODER;
        lastYEncoderRev = Config.REVERSE_Y_ENCODER;
    }

    private void updatePinpointConfigIfNeeded() {
        if (pinpoint == null) return;
        if (Config.PINPOINT_X_POD_OFFSET_IN != lastXOffset || Config.PINPOINT_Y_POD_OFFSET_IN != lastYOffset
                || Config.REVERSE_X_ENCODER != lastXEncoderRev || Config.REVERSE_Y_ENCODER != lastYEncoderRev) {
            applyPinpointSettings();
        }
    }

    private static int pipelineFor(boolean redAlliance) {
        return redAlliance ? Config.RED_PIPELINE : Config.BLUE_PIPELINE;
    }

    private void updateLimelightPipeline(boolean redAlliance, long now) {
        if (limelight == null) return;
        int wanted = pipelineFor(redAlliance);
        if (wanted == activeLimelightPipeline) return;
        if (wanted == attemptedPipeline && now - attemptedPipelineMs < 1000) return;

        attemptedPipeline = wanted;
        attemptedPipelineMs = now;
        activeLimelightPipeline = limelight.pipelineSwitch(wanted) ? wanted : -1;
    }

    private void updateCustomServo(long now) {
        if ((gateLeft == null && gateRight == null) || !Config.SERVO_ENABLED) return;

        if (lastServoUpdateMs == 0) {
            lastServoUpdateMs = now;
            return;
        }

        double dtSec = (now - lastServoUpdateMs) / 1000.0;
        lastServoUpdateMs = now;
        if (dtSec <= 0.0) return;

        if (Config.SERVO_AUTO_TIMER_ENABLED && servoTimerActive && !servoStatePos1 && Config.SERVO_TIMER_HOLD_MS > 0) {
            if (now - servoPos2StartMs >= Config.SERVO_TIMER_HOLD_MS) {
                servoStatePos1 = true;
                servoTimerActive = false;
                servoPos2StartMs = 0;
            }
        }

        targetServoAngleDeg = servoStatePos1 ? Config.SERVO_ANGLE_POS1_DEG : Config.SERVO_ANGLE_POS2_DEG;

        double distanceRemaining = Math.abs(targetServoAngleDeg - currentServoAngleDeg);
        double dir = Math.signum(targetServoAngleDeg - currentServoAngleDeg);

        if (distanceRemaining < 0.01) {
            currentServoAngleDeg = targetServoAngleDeg;
            currentServoVelocityDegPerSec = 0.0;
        } else if (Config.SERVO_SPEED_DEG_PER_SEC <= 0.0 || Config.SERVO_SPEED_DEG_PER_SEC >= 720.0) {
            currentServoAngleDeg = targetServoAngleDeg;
            currentServoVelocityDegPerSec = 0.0;
        } else {
            double maxSpeed = Config.SERVO_SPEED_DEG_PER_SEC;

            if (Config.SERVO_RAMP_DECEL_DISTANCE_DEG > 0.0 && distanceRemaining < Config.SERVO_RAMP_DECEL_DISTANCE_DEG) {
                double decelRamp = distanceRemaining / Config.SERVO_RAMP_DECEL_DISTANCE_DEG;
                maxSpeed = Math.max(10.0, maxSpeed * decelRamp);
            }

            if (Config.SERVO_RAMP_ACCEL_DEG_SEC2 > 0.0) {
                double maxVelChange = Config.SERVO_RAMP_ACCEL_DEG_SEC2 * dtSec;
                if (currentServoVelocityDegPerSec < maxSpeed) {
                    currentServoVelocityDegPerSec = Math.min(maxSpeed, currentServoVelocityDegPerSec + maxVelChange);
                } else {
                    currentServoVelocityDegPerSec = Math.max(maxSpeed, currentServoVelocityDegPerSec - maxVelChange);
                }
            } else {
                currentServoVelocityDegPerSec = maxSpeed;
            }

            double angleStep = currentServoVelocityDegPerSec * dtSec;
            if (angleStep >= distanceRemaining) {
                currentServoAngleDeg = targetServoAngleDeg;
                currentServoVelocityDegPerSec = 0.0;
            } else {
                currentServoAngleDeg += dir * angleStep;
            }
        }

        double range = Math.max(0.001, Config.SERVO_ANGLE_MAX_DEG - Config.SERVO_ANGLE_MIN_DEG);
        double normPos = (currentServoAngleDeg - Config.SERVO_ANGLE_MIN_DEG) / range;
        normPos = clip(normPos, 0.0, 1.0);
        if (Config.REVERSE_SERVO) normPos = 1.0 - normPos;

        double leftNormPos = normPos;
        double rightNormPos = Config.REVERSE_RIGHT_SERVO ? (1.0 - normPos) : normPos;

        if (gateLeft != null && Math.abs(leftNormPos - lastGateLeftPos) >= 0.0005) {
            gateLeft.setPosition(leftNormPos);
            lastGateLeftPos = leftNormPos;
        }
        if (gateRight != null && Math.abs(rightNormPos - lastGateRightPos) >= 0.0005) {
            gateRight.setPosition(rightNormPos);
            lastGateRightPos = rightNormPos;
        }
    }

    private double getFlowerPresetOutputPosition(int preset) {
        double position;
        switch (Math.max(1, Math.min(3, preset))) {
            case 1:
                position = Config.FLOWER_POSITION_1;
                break;
            case 2:
                position = Config.FLOWER_POSITION_2;
                break;
            case 3:
            default:
                position = Config.FLOWER_POSITION_3;
                break;
        }

        position = clip(position, 0.0, 1.0);
        if (Config.FLOWER_REVERSE) {
            position = 1.0 - position;
        }

        double minPosition = clip(Math.min(Config.FLOWER_MIN_POSITION, Config.FLOWER_MAX_POSITION), 0.0, 1.0);
        double maxPosition = clip(Math.max(Config.FLOWER_MIN_POSITION, Config.FLOWER_MAX_POSITION), 0.0, 1.0);
        return clip(position, minPosition, maxPosition);
    }

    private void updateFlowerServo(long now) {
        if (flowerServo == null || !Config.FLOWER_ENABLED) return;

        if (lastFlowerUpdateMs == 0L) {
            lastFlowerUpdateMs = now;
            flowerCurrentPosition = flowerTargetPosition;
        }

        double dtSec = Math.max(0.0, Math.min(0.10, (now - lastFlowerUpdateMs) / 1000.0));
        lastFlowerUpdateMs = now;
        if (dtSec <= 0.0) return;

        double error = flowerTargetPosition - flowerCurrentPosition;
        double distance = Math.abs(error);
        double tolerance = Math.max(0.0, Config.FLOWER_TARGET_TOLERANCE);
        int direction = distance > tolerance ? (error > 0.0 ? 1 : -1) : 0;

        if (direction != 0 && lastFlowerMoveDirection != 0 && direction != lastFlowerMoveDirection) {
            flowerCurrentSpeed = 0.0;
        }
        if (direction != 0) lastFlowerMoveDirection = direction;

        if (direction == 0) {
            flowerCurrentPosition = flowerTargetPosition;
            flowerCurrentSpeed = 0.0;
            lastFlowerMoveDirection = 0;
        } else if (Config.FLOWER_MAX_SPEED_PER_SEC <= 0.0) {
            flowerCurrentPosition = flowerTargetPosition;
            flowerCurrentSpeed = 0.0;
            lastFlowerMoveDirection = 0;
        } else {
            double desiredSpeed = Config.FLOWER_MAX_SPEED_PER_SEC;
            if (Config.FLOWER_DECEL_DISTANCE > 0.0 && distance < Config.FLOWER_DECEL_DISTANCE) {
                desiredSpeed *= clip(distance / Config.FLOWER_DECEL_DISTANCE, 0.0, 1.0);
            }

            double acceleration = Math.max(0.0, Config.FLOWER_ACCEL_PER_SEC2);
            if (acceleration > 0.0) {
                double maxSpeedChange = acceleration * dtSec;
                if (flowerCurrentSpeed < desiredSpeed) {
                    flowerCurrentSpeed = Math.min(desiredSpeed, flowerCurrentSpeed + maxSpeedChange);
                } else {
                    flowerCurrentSpeed = Math.max(desiredSpeed, flowerCurrentSpeed - maxSpeedChange);
                }
            } else {
                flowerCurrentSpeed = desiredSpeed;
            }

            double step = Math.min(distance, flowerCurrentSpeed * dtSec);
            flowerCurrentPosition += direction * step;
            if (Math.abs(flowerTargetPosition - flowerCurrentPosition) <= tolerance) {
                flowerCurrentPosition = flowerTargetPosition;
                flowerCurrentSpeed = 0.0;
                lastFlowerMoveDirection = 0;
            }
        }

        flowerCurrentPosition = clip(flowerCurrentPosition, 0.0, 1.0);
        double writeDeadband = Math.max(0.0, Config.FLOWER_WRITE_DEADBAND);
        if (Double.isNaN(lastFlowerServoOutput)
                || Math.abs(flowerCurrentPosition - lastFlowerServoOutput) >= writeDeadband) {
            flowerServo.setPosition(flowerCurrentPosition);
            lastFlowerServoOutput = flowerCurrentPosition;
        }
    }

    // =====================================================================
    // DRIVETRAIN & MECHANISM APPLY
    // =====================================================================

    private void runIntake(double targetPower) {
        if (intake == null) return;
        if (Math.abs(targetPower - lastIntakePower) >= 0.001) {
            intake.setPower(targetPower);
            lastIntakePower = targetPower;
        }
    }

    private void runShooter(long now, double targetVelocity) {
        if (shooter == null) return;

        double requestedVelocity = targetVelocity;
        shooterGoalVelocity = Double.isFinite(requestedVelocity) ? Math.max(0.0, requestedVelocity) : 0.0;

        if (requestedVelocity > 0.0) {
            if (shooterRampStartMs == 0L) shooterRampStartMs = now;
            double rampFraction = Config.SHOOTER_RAMP_UP_MS > 0
                    ? clip((double) (now - shooterRampStartMs) / Config.SHOOTER_RAMP_UP_MS, 0.0, 1.0)
                    : 1.0;
            requestedVelocity *= rampFraction;
        } else {
            shooterRampStartMs = 0L;
        }

        if (!Double.isFinite(requestedVelocity)) requestedVelocity = 0.0;
        requestedVelocity = Math.max(0.0, requestedVelocity);

        if (Math.abs(requestedVelocity - currentShooterVelocity) >= 1.0
                || (requestedVelocity == 0.0 && currentShooterVelocity != 0.0)) {
            currentShooterVelocity = requestedVelocity;
            shooter.setVelocity(currentShooterVelocity);
        }

        shooterTagState = requestedVelocity > 0.0 ? "RUNNING" : "OFF";
    }

    private static double getShooterVelocityForDistance(double distanceIn) {
        double d1 = Config.SHOOTER_DISTANCE_1_IN;
        double d2 = Config.SHOOTER_DISTANCE_2_IN;
        double d3 = Config.SHOOTER_DISTANCE_3_IN;
        double v1 = Config.SHOOTER_VELOCITY_1_TPS;
        double v2 = Config.SHOOTER_VELOCITY_2_TPS;
        double v3 = Config.SHOOTER_VELOCITY_3_TPS;

        if (!(d1 < d2 && d2 < d3)) return 0.0;
        if (!Double.isFinite(distanceIn)) return 0.0;
        if (distanceIn <= d1) return v1;
        if (distanceIn >= d3) return v3;

        if (distanceIn <= d2) {
            double t = (distanceIn - d1) / (d2 - d1);
            return v1 + t * (v2 - v1);
        }

        double t = (distanceIn - d2) / (d3 - d2);
        return v2 + t * (v3 - v2);
    }

    private void stopDrive() {
        setMotorPowersDirect(0.0, 0.0, 0.0, 0.0);
    }

    // =====================================================================
    // DRIVE CONTROL
    // =====================================================================

    private boolean isWheelTestCommand() {
        return gamepad1.right_bumper
                && (gamepad1.dpad_up || gamepad1.dpad_right || gamepad1.dpad_down || gamepad1.dpad_left);
    }

    private boolean hasManualStickInput() {
        double threshold = Math.max(0.0, Config.STICK_DEADZONE);
        return Math.abs(gamepad1.left_stick_x) > threshold
                || Math.abs(gamepad1.left_stick_y) > threshold
                || Math.abs(gamepad1.right_stick_x) > threshold;
    }

    private DriveCommand updateDriveControl(double robotX, double robotY, double robotHeadingDeg, TagView tag) {
        boolean alignRequested = Config.ALIGN_ENABLED && gamepad1.right_bumper;

        if (isWheelTestCommand()) {
            resetAlign("SUSPENDED (WHEEL TEST)");
            resetPositionHold();
            runWheelTest(driveCmd);
            return driveCmd;
        }

        if (alignRequested && tag != null && tag.valid) {
            resetPositionHold();
            alignTurnCmd = computeAlignTurn(tag);
            alignStatus = alignTurnCmd == 0.0 ? "ALIGNED" : "TURNING TO TAG";
            runDriverDrive(driveCmd, DriveOwner.TAG_ALIGN, robotHeadingDeg, alignTurnCmd);
            return driveCmd;
        }

        resetAlign(!Config.ALIGN_ENABLED ? "DISABLED (CONFIG)"
                : (alignRequested ? "NO TAG - RIGHT STICK ACTIVE" : "OFF"));

        if (hasManualStickInput()) {
            resetPositionHold();
            double stickTurn = Math.abs(gamepad1.right_stick_x) > Config.STICK_DEADZONE
                    ? gamepad1.right_stick_x : 0.0;
            runDriverDrive(driveCmd, DriveOwner.DRIVER, robotHeadingDeg, stickTurn);
            return driveCmd;
        }

        if (Config.HOLD_ENABLED && pinpoint != null) {
            runPositionHold(driveCmd, robotX, robotY, robotHeadingDeg);
            return driveCmd;
        }

        resetPositionHold();
        driveCmd.set(DriveOwner.STOPPED, 0.0, 0.0, 0.0);
        return driveCmd;
    }

    private void runWheelTest(DriveCommand out) {
        double power = 0.35;
        double fl = gamepad1.dpad_up ? power : 0.0;
        double fr = gamepad1.dpad_right ? power : 0.0;
        double bl = gamepad1.dpad_down ? power : 0.0;
        double br = gamepad1.dpad_left ? power : 0.0;
        out.setDirect(DriveOwner.WHEEL_TEST, fl, fr, bl, br);
    }

    private void runDriverDrive(DriveCommand out, DriveOwner owner, double robotHeadingDeg, double turn) {
        double stickForward = Math.abs(gamepad1.left_stick_y) > Config.STICK_DEADZONE
                ? -gamepad1.left_stick_y : 0.0;
        double stickRight = Math.abs(gamepad1.left_stick_x) > Config.STICK_DEADZONE
                ? gamepad1.left_stick_x : 0.0;
        if (Config.REVERSE_STRAFE_STICK) stickRight = -stickRight;

        double forward = stickForward;
        double strafeRight = stickRight;
        if (Config.FIELD_CENTRIC && pinpoint != null) {
            double rel = Math.toRadians(normalizeDegrees(robotHeadingDeg - fieldHeadingOffsetDeg));
            strafeRight = stickRight * Math.cos(rel) + stickForward * Math.sin(rel);
            forward = -stickRight * Math.sin(rel) + stickForward * Math.cos(rel);
        }

        out.set(owner, forward, strafeRight, turn);
    }

    // =====================================================================
    // TAG ALIGN (tx PID)
    // =====================================================================

    private double computeAlignTurn(TagView tag) {
        long nowNs = System.nanoTime();
        double error = tag.txDeg;

        double loopDtSec = alignLastLoopNs == 0L ? 0.0 : Math.min(0.1, (nowNs - alignLastLoopNs) / 1.0e9);
        alignLastLoopNs = nowNs;

        if (alignLastFrameNs == 0L || tag.frameStamp != alignLastFrameStamp) {
            if (alignLastFrameNs != 0L) {
                double frameDtSec = (nowNs - alignLastFrameNs) / 1.0e9;
                alignDerivative = (frameDtSec > 0.001 && frameDtSec <= 0.25)
                        ? (error - alignLastTxDeg) / frameDtSec : 0.0;
            }
            alignLastTxDeg = error;
            alignLastFrameStamp = tag.frameStamp;
            alignLastFrameNs = nowNs;
        }

        if (Math.abs(error) <= Math.max(0.0, Config.ALIGN_TOLERANCE_DEG)) {
            alignIntegral = 0.0;
            return 0.0;
        }

        double iTerm = 0.0;
        double ki = Math.max(0.0, Config.ALIGN_KI);
        if (ki > 0.0) {
            if (alignIntegral * error < 0.0) alignIntegral = 0.0;
            double limit = Math.max(0.0, Config.ALIGN_I_MAX) / ki;
            alignIntegral = clip(alignIntegral + error * loopDtSec, -limit, limit);
            iTerm = ki * alignIntegral;
        } else {
            alignIntegral = 0.0;
        }

        double maxTurn = clip(Config.ALIGN_MAX_TURN, 0.0, 1.0);
        double minTurn = clip(Config.ALIGN_MIN_TURN, 0.0, maxTurn);

        double pTerm = Math.max(0.0, Config.ALIGN_KP) * error;
        if (Math.abs(pTerm) < minTurn) pTerm = Math.copySign(minTurn, error);

        double dTerm = Math.max(0.0, Config.ALIGN_KD) * alignDerivative;
        double turn = clip(pTerm + iTerm + dTerm, -maxTurn, maxTurn);
        return turn;
    }

    private void resetAlign(String status) {
        alignIntegral = 0.0;
        alignDerivative = 0.0;
        alignLastTxDeg = 0.0;
        alignLastFrameStamp = 0.0;
        alignLastFrameNs = 0L;
        alignLastLoopNs = 0L;
        alignTurnCmd = 0.0;
        alignStatus = status;
    }

    // =====================================================================
    // POSITION HOLD
    // =====================================================================

    private void updateHoldMotionEstimate() {
        if (pinpoint == null) return;

        double x = pinpoint.getPosX(DistanceUnit.INCH);
        double y = pinpoint.getPosY(DistanceUnit.INCH);
        double heading = pinpoint.getHeading(AngleUnit.DEGREES);
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) {
            holdLastPoseNs = 0L;
            return;
        }

        long nowNs = System.nanoTime();
        if (holdLastPoseNs != 0L) {
            double dtSec = (nowNs - holdLastPoseNs) / 1.0e9;
            if (dtSec < 0.002) return;
            if (dtSec <= 0.25) {
                double alpha = clip(Config.HOLD_VELOCITY_FILTER_ALPHA, 0.01, 1.0);
                double rawVx = clip((x - holdLastXIn) / dtSec, -150.0, 150.0);
                double rawVy = clip((y - holdLastYIn) / dtSec, -150.0, 150.0);
                double rawRate = clip(normalizeDegrees(heading - holdLastHeadingDeg) / dtSec, -1000.0, 1000.0);
                holdVelXIps += alpha * (rawVx - holdVelXIps);
                holdVelYIps += alpha * (rawVy - holdVelYIps);
                holdHeadingRateDps += alpha * (rawRate - holdHeadingRateDps);
            } else {
                holdVelXIps = 0.0;
                holdVelYIps = 0.0;
                holdHeadingRateDps = 0.0;
            }
        }

        holdLastXIn = x;
        holdLastYIn = y;
        holdLastHeadingDeg = heading;
        holdLastPoseNs = nowNs;
    }

    private void runPositionHold(DriveCommand out, double x, double y, double heading) {
        boolean holdPosition = Config.HOLD_POSITION_ENABLED;
        boolean holdHeading = Config.HOLD_HEADING_ENABLED;
        if (!Config.HOLD_ENABLED || pinpoint == null || !(holdPosition || holdHeading)) {
            resetPositionHold();
            out.set(DriveOwner.STOPPED, 0.0, 0.0, 0.0);
            return;
        }

        if (String.valueOf(pinpoint.getDeviceStatus()).startsWith("FAULT")) {
            resetPositionHold();
            holdStatus = "PINPOINT FAULT - HOLD OFF";
            out.set(DriveOwner.STOPPED, 0.0, 0.0, 0.0);
            return;
        }

        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) {
            resetPositionHold();
            holdStatus = "BAD POSE - HOLD OFF";
            out.set(DriveOwner.STOPPED, 0.0, 0.0, 0.0);
            return;
        }

        long nowNs = System.nanoTime();

        if (holdPhase == HoldPhase.OFF) {
            holdPhase = HoldPhase.SETTLING;
            holdSettleStartNs = nowNs;
            holdStillSinceNs = 0L;
        }

        if (holdPhase == HoldPhase.SETTLING) {
            boolean still = Math.hypot(holdVelXIps, holdVelYIps) <= Math.max(0.0, Config.HOLD_SETTLE_SPEED_IPS)
                    && Math.abs(holdHeadingRateDps) <= Math.max(0.0, Config.HOLD_SETTLE_TURN_DPS);
            if (!still) {
                holdStillSinceNs = 0L;
            } else if (holdStillSinceNs == 0L) {
                holdStillSinceNs = nowNs;
            }

            boolean settled = holdStillSinceNs != 0L
                    && nowNs - holdStillSinceNs >= Math.max(0L, Config.HOLD_SETTLE_STILL_MS) * 1_000_000L;
            boolean timedOut = nowNs - holdSettleStartNs
                    >= Math.max(0L, Config.HOLD_SETTLE_TIMEOUT_MS) * 1_000_000L;
            if (!settled && !timedOut) {
                holdStatus = "SETTLING - WAITING TO STOP";
                out.set(DriveOwner.HOLD_SETTLE, 0.0, 0.0, 0.0);
                return;
            }

            holdTargetXIn = x;
            holdTargetYIn = y;
            holdTargetHeadingDeg = heading;
            holdPhase = HoldPhase.HOLDING;
        }

        holdErrXIn = holdTargetXIn - x;
        holdErrYIn = holdTargetYIn - y;
        holdErrHeadingDeg = normalizeDegrees(holdTargetHeadingDeg - heading);

        double giveUpIn = Config.HOLD_GIVE_UP_DISTANCE_IN;
        if (holdPosition && giveUpIn > 0.0 && Math.hypot(holdErrXIn, holdErrYIn) > giveUpIn) {
            holdTargetXIn = x;
            holdTargetYIn = y;
            holdErrXIn = 0.0;
            holdErrYIn = 0.0;
            holdGiveUpCount++;
        }

        double forwardCmd = 0.0;
        double strafeCmd = 0.0;
        if (holdPosition) {
            double errMag = Math.hypot(holdErrXIn, holdErrYIn);
            double speed = Math.hypot(holdVelXIps, holdVelYIps);
            boolean inTolerance = errMag <= Math.max(0.0, Config.HOLD_POSITION_TOLERANCE_IN);
            boolean slow = speed <= Math.max(0.0, Config.HOLD_VELOCITY_TOLERANCE_IPS);

            if (!(inTolerance && slow)) {
                double aggression = clip(Config.HOLD_AGGRESSION, 0.1, 3.0);
                double kp = Math.max(0.0, Config.HOLD_POSITION_KP) * aggression;
                double kd = Math.max(0.0, Config.HOLD_VELOCITY_KD) * aggression;
                double maxPower = clip(Config.HOLD_MAX_POWER, 0.0, 1.0);
                double minPower = clip(Config.HOLD_MIN_POWER, 0.0, maxPower);

                double pushX = kp * holdErrXIn;
                double pushY = kp * holdErrYIn;
                double pushMag = Math.hypot(pushX, pushY);
                if (!inTolerance && pushMag > 1e-6 && pushMag < minPower) {
                    double floorScale = minPower / pushMag;
                    pushX *= floorScale;
                    pushY *= floorScale;
                }

                double outX = pushX - kd * holdVelXIps;
                double outY = pushY - kd * holdVelYIps;

                double outMag = Math.hypot(outX, outY);
                if (outMag > maxPower && outMag > 1e-6) {
                    double limitScale = maxPower / outMag;
                    outX *= limitScale;
                    outY *= limitScale;
                }

                double headingRad = Math.toRadians(heading);
                double cos = Math.cos(headingRad);
                double sin = Math.sin(headingRad);
                forwardCmd = outX * cos + outY * sin;
                strafeCmd = (outX * sin - outY * cos) * Math.max(0.0, Config.HOLD_STRAFE_MULTIPLIER);
                if (Config.HOLD_REVERSE_FORWARD) forwardCmd = -forwardCmd;
                if (Config.HOLD_REVERSE_STRAFE) strafeCmd = -strafeCmd;
            }
        }

        double turnCmd = 0.0;
        if (holdHeading) {
            if (Math.abs(holdErrHeadingDeg) > Math.max(0.0, Config.HOLD_HEADING_TOLERANCE_DEG)) {
                double maxTurn = clip(Config.HOLD_HEADING_MAX_TURN, 0.0, 1.0);
                double minTurn = clip(Config.HOLD_HEADING_MIN_TURN, 0.0, maxTurn);

                double pTurn = Math.max(0.0, Config.HOLD_HEADING_KP) * holdErrHeadingDeg;
                if (Math.abs(pTurn) < minTurn) {
                    pTurn = Math.copySign(minTurn, holdErrHeadingDeg);
                }
                double ccwTurn = clip(pTurn - Math.max(0.0, Config.HOLD_HEADING_KD) * holdHeadingRateDps,
                        -maxTurn, maxTurn);

                turnCmd = (Config.HOLD_HEADING_REVERSE ? 1.0 : -1.0) * ccwTurn;
            }
        }

        if (!Double.isFinite(forwardCmd) || !Double.isFinite(strafeCmd) || !Double.isFinite(turnCmd)) {
            resetPositionHold();
            holdStatus = "BAD HOLD OUTPUT - HOLD OFF";
            out.set(DriveOwner.STOPPED, 0.0, 0.0, 0.0);
            return;
        }

        holdCmdForward = forwardCmd;
        holdCmdStrafeRight = strafeCmd;
        holdCmdTurn = turnCmd;
        holdStatus = "HOLDING";
        out.set(DriveOwner.POSITION_HOLD, forwardCmd, strafeCmd, turnCmd);
    }

    private void resetPositionHold() {
        holdPhase = HoldPhase.OFF;
        holdSettleStartNs = 0L;
        holdStillSinceNs = 0L;
        holdErrXIn = 0.0;
        holdErrYIn = 0.0;
        holdErrHeadingDeg = 0.0;
        holdCmdForward = 0.0;
        holdCmdStrafeRight = 0.0;
        holdCmdTurn = 0.0;
        holdStatus = "ARMED - WAITING FOR NEUTRAL STICKS";
    }

    // =====================================================================
    // DRIVETRAIN OUTPUT
    // =====================================================================

    private void applyDriveCommand(DriveCommand command) {
        if (command.directWheelPowers) {
            setMotorPowersDirect(command.frontLeftPower, command.frontRightPower,
                    command.backLeftPower, command.backRightPower);
            return;
        }

        setRobotDrive(command.forward, command.strafeRight, command.turn);
    }

    private void setRobotDrive(double forward, double strafeRight, double turn) {
        if (Config.INVERT_FORWARD) {
            forward = -forward;
            strafeRight = -strafeRight;
        }
        if (Config.REVERSE_DRIVE_FORWARD) forward = -forward;
        if (Config.REVERSE_DRIVE_TURN) turn = -turn;

        double fl = forward + strafeRight + turn;
        double fr = forward - strafeRight - turn;
        double bl = forward - strafeRight + turn;
        double br = forward + strafeRight - turn;
        setMotorPowersDirect(fl, fr, bl, br);
    }

    private void setMotorPowersDirect(double fl, double fr, double bl, double br) {
        if (Config.REVERSE_FRONT_LEFT) fl = -fl;
        if (Config.REVERSE_FRONT_RIGHT) fr = -fr;
        if (Config.REVERSE_BACK_LEFT) bl = -bl;
        if (Config.REVERSE_BACK_RIGHT) br = -br;

        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        if (max > 1.0) {
            fl /= max; fr /= max; bl /= max; br /= max;
        }

        if (Math.abs(fl - lastAppliedFL) > 0.0005) {
            if (frontLeft != null) frontLeft.setPower(fl);
        }
        lastAppliedFL = fl;

        if (Math.abs(fr - lastAppliedFR) > 0.0005) {
            if (frontRight != null) frontRight.setPower(fr);
        }
        lastAppliedFR = fr;

        if (Math.abs(bl - lastAppliedBL) > 0.0005) {
            if (backLeft != null) backLeft.setPower(bl);
        }
        lastAppliedBL = bl;

        if (Math.abs(br - lastAppliedBR) > 0.0005) {
            if (backRight != null) backRight.setPower(br);
        }
        lastAppliedBR = br;
    }

    // =====================================================================
    // LIMELIGHT READING
    // =====================================================================

    private static class TagView {
        int tagId = -1;
        double txDeg = 0.0;
        double distanceIn = Double.NaN;
        double frameStamp = 0.0;
        boolean valid = false;

        void set(int id, double tx, double dist, double stamp) {
            this.tagId = id;
            this.txDeg = tx;
            this.distanceIn = dist;
            this.frameStamp = stamp;
            this.valid = true;
        }

        void invalidate() {
            this.valid = false;
        }
    }

    private boolean readLimelight() {
        tagView.invalidate();
        latestTargetDistanceIn = 0.0;

        if (limelight == null) {
            tagDebug = "NO LIMELIGHT IN ROBOT CONFIG";
            return false;
        }

        LLResult result = limelight.getLatestResult();
        if (result == null) {
            tagDebug = "NO LIMELIGHT RESULT";
            return false;
        }

        int expectedPipeline = pipelineFor(lockedRed);
        if (result.getPipelineIndex() != expectedPipeline) {
            tagDebug = "WRONG PIPELINE: GOT " + result.getPipelineIndex() + " / EXPECTED " + expectedPipeline;
            return false;
        }

        long resultAgeMs = limelight.getTimeSinceLastUpdate();
        if (resultAgeMs > Config.LIMELIGHT_MAX_RESULT_AGE_MS) {
            tagDebug = "STALE LIMELIGHT RESULT (" + resultAgeMs + " ms)";
            return false;
        }

        List<LLResultTypes.FiducialResult> fiducials = result.isValid() ? result.getFiducialResults() : null;
        double txDeg = Config.ALIGN_INVERT_TX ? -result.getTx() : result.getTx();
        if (fiducials == null || fiducials.isEmpty() || !Double.isFinite(txDeg)) {
            tagDebug = "NO TAG DETECTED";
            return false;
        }

        LLResultTypes.FiducialResult tag = fiducials.get(0);
        double distanceIn = Double.NaN;
        try {
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose != null && pose.getPosition() != null) {
                Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
                double range = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
                if (Double.isFinite(range) && range > 0.0) {
                    distanceIn = range;
                    latestTargetDistanceIn = range;
                }
            }
        } catch (Exception ignored) {
        }

        tagView.set(tag.getFiducialId(), txDeg, distanceIn, result.getTimestamp());
        tagDebug = String.format(Locale.US, "TAG #%d | TX %+.1f deg | RANGE %.1f in",
                tag.getFiducialId(), txDeg, latestTargetDistanceIn);
        return true;
    }

    // =====================================================================
    // TELEMETRY
    // =====================================================================

    private void updateInitTelemetry() {
        telemetry.addLine("[D-pad Up/Down/Right] Flower Positions 1/2/3");
        double volts = getBatteryVoltage(System.currentTimeMillis());
        String voltStatus = volts < 11.5 ? "(CRITICAL LOW BATTERY!)" : (volts < 12.0 ? "(LOW BATTERY)" : "(GOOD)");
        LLResult llResult = limelight != null ? limelight.getLatestResult() : null;

        telemetry.addLine("=== ROBERTA DEV FSM (DEBUG) ===");
        telemetry.addData("Battery Voltage", "%.2f V %s", volts, voltStatus);
        telemetry.addData("Alliance", Config.RED_ALLIANCE ? "RED" : "BLUE");
        telemetry.addData("Limelight pipeline", "want %d | camera reports %s",
                pipelineFor(Config.RED_ALLIANCE),
                llResult != null ? String.valueOf(llResult.getPipelineIndex()) : "N/A");
        telemetry.addData("Drive mode", Config.FIELD_CENTRIC ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
        telemetry.addData("Shooter tag-loss hold", "%d ms", Config.SHOOTER_TAG_LOST_HOLD_MS);
        telemetry.addData("Tag Align (Cross/A)", Config.ALIGN_ENABLED ? "ENABLED" : "DISABLED");
        telemetry.addData("Drive motors found", "FL %s | FR %s | BL %s | BR %s",
                frontLeft != null ? "yes" : "NO", frontRight != null ? "yes" : "NO",
                backLeft != null ? "yes" : "NO", backRight != null ? "yes" : "NO");
        telemetry.addData("Drive motor map", "FL=%s | FR=%s | BL=%s | BR=%s",
                Config.FRONT_LEFT_NAME, Config.FRONT_RIGHT_NAME,
                Config.BACK_LEFT_NAME, Config.BACK_RIGHT_NAME);

        telemetry.addLine("--- SENSORS & ACTUATORS ---");
        telemetry.addData("Limelight", limelight != null && limelight.isConnected() ? "CONNECTED" : "DISCONNECTED");
        telemetry.addData("RGB light", rgbLight != null ? "FOUND" : "NOT FOUND (check config name)");
        telemetry.addData("Pinpoint", pinpoint != null
                ? String.format(Locale.US, "X %.1f, Y %.1f, H %.1f deg",
                pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                headingDeg())
                : "DISCONNECTED");
        telemetry.addData("Shooter", shooter != null
                ? String.format(Locale.US, "%s | Distance mode: %s | PIDF: [%.0f, %.0f, %.0f, %.0f]",
                Config.SHOOTER_ENABLED ? "ENABLED" : "DISABLED",
                Config.SHOOTER_DISTANCE_CONTROL_ENABLED ? "ON" : "OFF",
                Config.SHOOTER_PIDF_P, Config.SHOOTER_PIDF_I, Config.SHOOTER_PIDF_D, Config.SHOOTER_PIDF_F)
                : "NOT FOUND (Name: '" + Config.SHOOTER_NAME + "')");
        telemetry.addData("Gate Servos", (gateLeft != null || gateRight != null)
                ? String.format(Locale.US, "%s | Left: '%s' (%s) | Right: '%s' (%s)",
                Config.SERVO_ENABLED ? "ENABLED" : "DISABLED",
                Config.GATE_LEFT_NAME, gateLeft != null ? "OK" : "MISSING",
                Config.GATE_RIGHT_NAME, gateRight != null ? "OK" : "MISSING")
                : "NOT FOUND");
        telemetry.addData("Flower Servo", flowerServo != null
                ? String.format(Locale.US, "%s (Name: '%s') | Preset %d | Target %.3f",
                Config.FLOWER_ENABLED ? "ENABLED" : "DISABLED", Config.FLOWER_SERVO_NAME,
                flowerPreset, flowerTargetPosition)
                : "NOT FOUND (Name: '" + Config.FLOWER_SERVO_NAME + "')");
        telemetry.addData("Agitate", "Intake %s | Flower %s",
                Config.INTAKE_AGITATE_ENABLED ? "ENABLED" : "DISABLED",
                Config.FLOWER_AGITATE_ENABLED ? "ENABLED" : "DISABLED");
        telemetry.addData("Pod offsets (in)", "X %.4f | Y %.4f %s",
                Config.PINPOINT_X_POD_OFFSET_IN, Config.PINPOINT_Y_POD_OFFSET_IN,
                (Config.PINPOINT_X_POD_OFFSET_IN == 0.0 && Config.PINPOINT_Y_POD_OFFSET_IN == 0.0)
                        ? "(BOTH 0.0 - measure them for a good position hold)" : "");
        telemetry.addData("Pinpoint status", pinpoint != null ? pinpoint.getDeviceStatus() : "NOT FOUND");
        telemetry.addData("Pinpoint frequency", pinpoint != null
                ? String.format(Locale.US, "%.0f Hz", pinpoint.getFrequency()) : "N/A");
        telemetry.addData("Pod directions", "X %s | Y %s",
                Config.REVERSE_X_ENCODER ? "REVERSED" : "FORWARD",
                Config.REVERSE_Y_ENCODER ? "REVERSED" : "FORWARD");

        telemetry.addLine("--- CONTROLS ---");
        telemetry.addLine("[L2] Intake IN | [L1] Intake OUT | [R2] Shooter");
        telemetry.addLine("[Square/X] Toggle Alliance (Init) / Gate Servo (TeleOp)");
        telemetry.addLine("[Cross/A hold] Tag align (replaces right stick X)");
        telemetry.addLine(Config.INTAKE_AGITATE_ENABLED
                ? "[Circle/B hold] Intake agitate"
                : "[Circle/B] Flower Position 3");
        telemetry.addLine("[D-pad Up/Down] Flower Positions 1/2 | [D-pad Right hold] Flower agitate at Position 2");
        telemetry.addLine("[Triangle/Y / Options] Re-zero | [D-pad Left] Field/Robot | [R1 + D-pad] Wheel test");
        telemetry.addLine("Any drive-stick deflection releases the position hold; hold runs only at neutral.");
        telemetry.update();
    }

    private void updateFastTelemetry(double robotX, double robotY, double robotHeadingDeg, TagView tag) {
        telemetry.addData("FSM STATE", wantedState.toString());
        telemetry.addData("ALIGN DEBUG", "Cross=%s | enabled=%s | tag=%s | owner=%s",
                gamepad1.a, Config.ALIGN_ENABLED, tag != null && tag.valid, currentDriveOwner);
        telemetry.addData("ALIGN STATUS", "%s | tx=%.2f | turn=%.3f",
                alignStatus, tag != null && tag.valid ? tag.txDeg : 0.0, alignTurnCmd);
        telemetry.addData("Mode", assistStatus);
        telemetry.addData("Drive Owner", currentDriveOwner);
        telemetry.addData("Drive Inputs", "LX %+.3f | LY %+.3f | RX %+.3f | Deadzone %.2f | wheelTest %s",
                gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x,
                Config.STICK_DEADZONE, isWheelTestCommand());
        telemetry.addData("Applied Motor Power", "FL %+.2f | FR %+.2f | BL %+.2f | BR %+.2f",
                lastAppliedFL, lastAppliedFR, lastAppliedBL, lastAppliedBR);
        double volts = getBatteryVoltage(System.currentTimeMillis());
        telemetry.addData("Battery", "%.2f V", volts);
        telemetry.addData("Drive", !Config.FIELD_CENTRIC ? "ROBOT-CENTRIC"
                : (pinpoint == null ? "FIELD-CENTRIC (NO PINPOINT)" : "FIELD-CENTRIC"));
        telemetry.addData("Heading vs Zero", "%.1f deg", normalizeDegrees(robotHeadingDeg - fieldHeadingOffsetDeg));
        telemetry.addData("Alliance", "%s (pipeline %d)", lockedRed ? "RED" : "BLUE", pipelineFor(lockedRed));
        telemetry.addData("Pose", "X %.1f | Y %.1f | H %.1f", robotX, robotY, robotHeadingDeg);
        telemetry.addData("Pinpoint Status / Hz", pinpoint != null
                ? String.format(Locale.US, "%s / %.0f Hz", pinpoint.getDeviceStatus(), pinpoint.getFrequency())
                : "NOT CONNECTED");
        telemetry.addData("Position Hold", holdStatus);

        double actualVel = shooter != null ? shooter.getVelocity() : 0.0;
        double range = (tag != null && tag.valid) ? tag.distanceIn : 0.0;
        telemetry.addData("Shooter", shooter != null
                ? String.format(Locale.US, "Target %.0f | Actual %.0f | Range %.1f",
                currentShooterVelocity, actualVel, range)
                : "NOT FOUND");
        telemetry.addData("Shooter Tag State", shooterTagState);
        telemetry.addData("Shooter Up To Speed", isShooterUpToSpeed() ? "YES" : "NO");
        telemetry.addData("Intake Power", "%.2f", lastIntakePower);
        telemetry.addData("Gate Target", gateTargetPos2 ? "POS 2" : "POS 1");
        telemetry.addData("Flower Preset", flowerPreset);
    }

    private void updateSlowTelemetry(double robotX, double robotY, double robotHeadingDeg, TagView tag) {
        telemetry.addLine("=== ROBERTA DEV FSM (DEBUG SLOW) ===");
        double volts = getBatteryVoltage(System.currentTimeMillis());
        String voltStatus = volts < 11.5 ? "(CRITICAL LOW BATTERY!)" : (volts < 12.0 ? "(LOW BATTERY)" : "(GOOD)");
        telemetry.addData("Battery Voltage", "%.2f V %s", volts, voltStatus);
        telemetry.addData("TAG DEBUG", tagDebug);
        telemetry.addData("Drive Motor Map", "FL=%s FR=%s BL=%s BR=%s",
                Config.FRONT_LEFT_NAME, Config.FRONT_RIGHT_NAME,
                Config.BACK_LEFT_NAME, Config.BACK_RIGHT_NAME);
        telemetry.addData("Shooter PIDF", "[P %.0f, I %.0f, D %.0f, F %.0f]",
                Config.SHOOTER_PIDF_P, Config.SHOOTER_PIDF_I, Config.SHOOTER_PIDF_D, Config.SHOOTER_PIDF_F);
        telemetry.addData("Shooter Distance Mode", Config.SHOOTER_DISTANCE_CONTROL_ENABLED
                ? "INTERPOLATED / CLAMPED" : String.format(Locale.US, "FIXED %.0f t/s", Config.SHOOTER_MANUAL_VELOCITY));
        telemetry.addData("Feeder Gates", (gateLeft != null || gateRight != null)
                ? String.format(Locale.US, "%s | Target %.1f deg | Actual %.1f deg",
                servoStatePos1 ? "POS 1" : "POS 2",
                targetServoAngleDeg, currentServoAngleDeg)
                : "None");
        telemetry.addData("Flower Servo", flowerServo != null
                ? String.format(Locale.US, "%s | Preset %d | Target %.3f | Commanded %.3f | Speed %.3f/s",
                Config.FLOWER_ENABLED ? "ENABLED" : "DISABLED",
                flowerPreset, flowerTargetPosition, flowerCurrentPosition, flowerCurrentSpeed)
                : "NOT FOUND");
        telemetry.addData("Agitating", "Intake %s | Flower %s",
                agitateStartMs != 0L ? "YES" : "NO",
                flowerCurrentPosition != flowerTargetPosition ? "YES" : "NO");
        telemetry.addData("Tag Align", alignStatus);
        telemetry.addData("align_tx_deg", tag != null && tag.valid ? tag.txDeg : 0.0);
        telemetry.addData("align_turn", alignTurnCmd);

        if (holdPhase == HoldPhase.HOLDING) {
            telemetry.addData("Hold Target", "X %.2f in | Y %.2f in | H %.1f deg",
                    holdTargetXIn, holdTargetYIn, holdTargetHeadingDeg);
            telemetry.addData("Hold Error", "X %+.2f | Y %+.2f in | H %+.1f deg",
                    holdErrXIn, holdErrYIn, holdErrHeadingDeg);
            telemetry.addData("Hold Cmd Fwd/Right/Turn", "%+.3f / %+.3f / %+.3f",
                    holdCmdForward, holdCmdStrafeRight, holdCmdTurn);
            telemetry.addData("Hold Velocity", "X %+.2f | Y %+.2f in/s | turn %+.1f deg/s",
                    holdVelXIps, holdVelYIps, holdHeadingRateDps);
            if (holdGiveUpCount > 0) {
                telemetry.addData("Hold Give-ups", holdGiveUpCount);
            }
            if (Config.HOLD_DEBUG_TELEMETRY) {
                telemetry.addData("hold_err_in", Math.hypot(holdErrXIn, holdErrYIn));
                telemetry.addData("hold_speed_ips", Math.hypot(holdVelXIps, holdVelYIps));
                telemetry.addData("hold_heading_err_deg", holdErrHeadingDeg);
            }
        }
    }

    // =====================================================================
    // UTILITIES
    // =====================================================================

    private static double clip(double val, double low, double high) {
        return Math.max(low, Math.min(high, val));
    }

    private static double normalizeDegrees(double angle) {
        angle = angle % 360.0;
        if (angle > 180.0) angle -= 360.0;
        if (angle < -180.0) angle += 360.0;
        return angle;
    }

    private double getBatteryVoltage(long now) {
        if (batteryVoltageSensor != null && (now - lastVoltageReadMs > 250 || lastVoltageReadMs == 0)) {
            try {
                double v = batteryVoltageSensor.getVoltage();
                if (v > 1.0) {
                    cachedBatteryVoltage = v;
                }
            } catch (Exception ignored) {
            }
            lastVoltageReadMs = now;
        }
        return cachedBatteryVoltage;
    }

    // =====================================================================
    // NESTED CLASSES
    // =====================================================================

    private static final class DriveCommand {
        DriveOwner owner;
        double forward;
        double strafeRight;
        double turn;
        boolean directWheelPowers;
        double frontLeftPower;
        double frontRightPower;
        double backLeftPower;
        double backRightPower;

        void set(DriveOwner o, double f, double s, double t) {
            this.owner = o;
            this.forward = f;
            this.strafeRight = s;
            this.turn = t;
            this.directWheelPowers = false;
        }

        void setDirect(DriveOwner o, double fl, double fr, double bl, double br) {
            this.owner = o;
            this.directWheelPowers = true;
            this.frontLeftPower = fl;
            this.frontRightPower = fr;
            this.backLeftPower = bl;
            this.backRightPower = br;
            this.forward = 0.0;
            this.strafeRight = 0.0;
            this.turn = 0.0;
        }
    }
}
