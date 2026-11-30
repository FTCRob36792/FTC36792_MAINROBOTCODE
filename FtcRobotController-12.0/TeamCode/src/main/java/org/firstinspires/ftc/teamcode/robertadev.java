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

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;
import java.util.Locale;

/**
 * BIOBUZZ TeleOp (driver controls, Pinpoint hold, outer-tag yaw alignment, distance-interpolated shooter)
 *
 * PS5 DualSense / FTC Gamepad 1 controls (standard FTC button fields):
 *  - Left stick: field-centric mecanum forward/back and strafe
 *  - Right stick X: robot rotation
 *  - Driver stick input has absolute drivetrain priority and never mixes with hold corrections
 *  - Pinpoint X/Y and heading hold engage only when all driver drive-stick axes are neutral
 *  - Each loop selects one DriveCommand and writes the drivetrain exactly once
 *  - Position hold is bypassed while AprilTag alignment is active
 *  - Cross (A): yaw-align to the closest OUTER tag of the locked alliance; press again to cancel
 *  - Square (X) during INIT: toggle RED / BLUE alliance
 *  - Square (X) during TeleOp: toggle feeder servo between positions 1 and 2
 *  - Circle (B): command Flower servo Position 3
 *  - D-pad Up / Down (without R1): command Flower servo Position 1 / Position 2
 *  - Triangle (Y) / Options: re-zero field heading
 *  - D-pad Left: toggle field-centric / robot-centric driving
 *  - R1 + D-pad: individual wheel test (takes priority over Flower D-pad commands)
 *  - L1: intake OUT; L2: intake IN
 *  - R2: shooter ON (distance-interpolated encoder velocity from the outer tag)
 *
 * ---------------------------------------------------------------------------------------
 * SHOOTER TAG-LOSS GRACE
 *  - While R2 is held, the shooter follows the range to the closest outer tag.
 *  - If the tag drops out, the last known velocity is held for SHOOTER_TAG_LOST_HOLD_MS.
 *  - If the tag is still lost after that, the shooter is turned off.
 *  - If the tag comes back while R2 is still held, the shooter spins back up automatically.
 *  - Releasing R2 clears the remembered velocity, so a new press never reuses a stale range.
 * ---------------------------------------------------------------------------------------
 * POSITION HOLD TUNING GUIDE (all values live in Config section 2B, editable in FTC Dashboard)
 *  1. Use the Pedro Pathing Pinpoint tuner X/Y pod offsets in inches (section 6). Wrong offsets make a rotation
 *     look like translation, which is the classic "runs away when pushed hard" cause.
 *  2. Leave HOLD_HEADING_ENABLED = true so a push cannot spin the robot.
 *  3. Open Dashboard graph: hold_err_in, hold_speed_ips, hold_heading_err_deg.
 *  4. Push the robot, release, and watch it settle:
 *       - Overshoots / bounces  -> raise HOLD_VELOCITY_KD slightly, or lower KP / MAX_POWER
 *       - Too soft / sags       -> raise HOLD_POSITION_KP or HOLD_MAX_POWER gradually
 *       - Chatters at rest      -> raise HOLD_POSITION_TOLERANCE_IN or lower HOLD_MIN_POWER
 *       - Overall response      -> adjust HOLD_AGGRESSION in small steps
 *  5. HOLD_RUNAWAY_GUARD_ENABLED limits the error vector to HOLD_MAX_ERROR_IN; it does NOT
 *     recapture a new target. Confirm axis directions and pod offsets before raising power.
 * ---------------------------------------------------------------------------------------
 */

@TeleOp(name = "ROBERTA DEV", group = "Tele-Op")
public class robertadev extends LinearOpMode {

    @com.acmerobotics.dashboard.config.Config
    public static class Config {
        // =====================================================================
        // 1. SHOOTER & FEEDER SUBSYSTEM
        // =====================================================================

        // ---------- Shooter motor control ----------
        public static boolean SHOOTER_ENABLED = true;
        public static boolean REVERSE_SHOOTER = false;
        public static boolean SHOOTER_DISTANCE_CONTROL_ENABLED = true;
        public static double SHOOTER_MANUAL_VELOCITY = 1800.0; // Used only when distance control is disabled
        public static long SHOOTER_RAMP_UP_MS = 0;              // 0 = command full target immediately

        // ---------- Distance-to-velocity calibration (encoder ticks/second) ----------
        // Linear interpolation is used between these three measured points.
        // Values outside the measured distance range clamp to the nearest endpoint.
        // Re-measure these against the OUTER tag you actually shoot from.
        public static double SHOOTER_DISTANCE_1_IN = 45.0;
        public static double SHOOTER_VELOCITY_1_TPS = 1650.0;
        public static double SHOOTER_DISTANCE_2_IN = 55.0;
        public static double SHOOTER_VELOCITY_2_TPS = 1800.0;
        public static double SHOOTER_DISTANCE_3_IN = 65.0;
        public static double SHOOTER_VELOCITY_3_TPS = 2000.0;

        // ---------- Outer AprilTags used for shooter range and yaw alignment ----------
        // Two outer tags per alliance. Of the two, whichever is closest to the camera crosshair
        // is used, so range and alignment stay stable while the robot turns.
        // -1 disables a slot. (RED = 33 / 34, BLUE = 38 / 45)
        public static int RED_OUTER_TAG_ID_1 = 33;
        public static int RED_OUTER_TAG_ID_2 = 34;
        public static int BLUE_OUTER_TAG_ID_1 = 38;
        public static int BLUE_OUTER_TAG_ID_2 = 45;

        // ---------- Tag-loss grace period (false-loss protection) ----------
        // If the tag drops out while R2 is held, keep the last known velocity for this long.
        // If it is still gone after this, the shooter turns off. It spins back up if the tag
        // returns while R2 is still held. 0 = kill the shooter the instant the tag is lost.
        public static long SHOOTER_TAG_LOST_HOLD_MS = 750;

        // ---------- Shooter motor velocity PIDF (applied live when edited in Dashboard) ----------
        public static double SHOOTER_PIDF_P = 100.0;
        public static double SHOOTER_PIDF_I = 0.0;
        public static double SHOOTER_PIDF_D = 0.0;
        public static double SHOOTER_PIDF_F = 15.0;

        // ---------- Feeder servo ----------
        public static boolean SERVO_ENABLED = true;
        public static boolean REVERSE_SERVO = false;
        public static double SERVO_ANGLE_POS1_DEG = 0.0;
        public static double SERVO_ANGLE_POS2_DEG = 90.0;
        public static double SERVO_ANGLE_MIN_DEG = 0.0;
        public static double SERVO_ANGLE_MAX_DEG = 180.0;
        public static double SERVO_SPEED_DEG_PER_SEC = 0.0;
        public static double SERVO_RAMP_ACCEL_DEG_SEC2 = 0.0;
        public static double SERVO_RAMP_DECEL_DISTANCE_DEG = 0.0;
        public static boolean SERVO_AUTO_TIMER_ENABLED = true;
        public static long SERVO_TIMER_HOLD_MS = 2500;

        // =====================================================================
        // 1B. FLOWER SERVO (THREE DRIVER-SELECTABLE PRESETS)
        // =====================================================================
        public static boolean FLOWER_ENABLED = true;          // Master enable for the separate Flower servo
        public static String FLOWER_SERVO_NAME = "flower";    // Exact Robot Configuration hardware name
        public static int FLOWER_START_PRESET = 1;            // Preset commanded at initialization: 1, 2, or 3

        // Servo positions are normalized values from 0.0 to 1.0. These are starting examples;
        // calibrate against the actual linkage and keep the servo away from mechanical end stops.
        public static double FLOWER_POSITION_1 = 0.40;        // D-pad UP
        public static double FLOWER_POSITION_2 = 0.0;         // D-pad DOWN
        public static double FLOWER_POSITION_3 = 0.15;        // Circle / B

        // Software travel limits applied to the final servo output, after optional reversal.
        public static double FLOWER_MIN_POSITION = 0.00;      // Lowest allowed output position
        public static double FLOWER_MAX_POSITION = 1.00;      // Highest allowed output position
        public static boolean FLOWER_REVERSE = false;         // Mirror all three preset positions (1 - position)

        // Optional motion profile. A speed of 0 moves directly to the requested position.
        // Speed is normalized servo-position units per second; acceleration is units per second^2.
        public static double FLOWER_MAX_SPEED_PER_SEC = 0.0;   // 0 = direct command / no software speed limit
        public static double FLOWER_ACCEL_PER_SEC2 = 0.0;      // 0 = no acceleration ramp
        public static double FLOWER_DECEL_DISTANCE = 0.0;      // Begin slowing within this position distance; 0 = disabled

        // Output update tolerances. Increase slightly if tiny servo commands cause bus chatter.
        public static double FLOWER_TARGET_TOLERANCE = 0.001;  // Snap to target within this position difference
        public static double FLOWER_WRITE_DEADBAND = 0.001;    // Minimum output change before another setPosition() call

        // =====================================================================
        // 2. INTAKE SUBSYSTEM
        // =====================================================================
        public static boolean REVERSE_INTAKE = false;         // Reverse intake motor spinning direction
        public static double INTAKE_IN_POWER = 0.8;           // Motor power when pulling items IN (Left Trigger)
        public static double INTAKE_OUT_POWER = 0.9;          // Motor power when ejecting items OUT (Left Bumper)
        public static double TRIGGER_THRESHOLD = 0.1;         // Trigger threshold to activate intake / shooter

        // =====================================================================
        // 2B. POSITION HOLD (ODOMETRY TRANSLATION BRAKE) - TUNE THESE FIRST
        // =====================================================================
        // Captures Pinpoint X/Y and heading only after all three drive-stick axes are neutral.
        // Any drive-stick input suspends every hold correction.

        // ---------- Master switches ----------
        public static boolean TRANSLATION_HOLD_ENABLED = false;   // Master on/off for position hold
        public static boolean HOLD_HEADING_ENABLED = false;       // Also hold heading while hold is active so pushes can't spin the robot
        public static boolean HOLD_RUNAWAY_GUARD_ENABLED = false; // Clamp error magnitude to HOLD_MAX_ERROR_IN

        // ---------- One-knob tuning ----------
        public static double HOLD_AGGRESSION = 0.75;             // Overall strength multiplier for translation hold

        // ---------- Translation controller (field-frame PD, then rotate to robot frame) ----------
        public static double HOLD_POSITION_KP = 0.12;            // Power per inch of field-position error
        public static double HOLD_VELOCITY_KD = 0.035;           // Power per inch/sec of field-frame velocity
        public static double HOLD_MAX_POWER = 0.25;              // Max correction per field axis; verify directions before raising
        public static double HOLD_MIN_POWER = 0.05;              // Minimum correction to overcome drivetrain friction
        public static double HOLD_POSITION_TOLERANCE_IN = 0.25;  // Matches realistic Pinpoint tracking tolerance
        public static double HOLD_VELOCITY_TOLERANCE_IPS = 0.60; // Speed deadband inside position tolerance
        public static double HOLD_VELOCITY_FILTER_ALPHA = 0.30;  // Low-pass filter for pose-delta velocity (0-1; higher = faster)
        public static long HOLD_ENGAGE_DELAY_MS = 120;           // Capture release pose immediately; wait briefly before applying hold power

        // ---------- Heading hold while position hold is active ----------
        public static double HOLD_HEADING_KP = 0.015;            // Turn power per degree of heading error
        public static double HOLD_HEADING_MAX_TURN = 0.30;       // Max turn power from heading hold
        public static double HOLD_HEADING_TOLERANCE_DEG = 1.0;   // Ignore heading error smaller than this
        public static boolean HOLD_HEADING_REVERSE = false;      // Flip if heading hold pushes the robot AWAY from its target heading

        // ---------- Safety net ----------
        public static double HOLD_MAX_ERROR_IN = 5.0;            // Maximum error magnitude used by the hold controller (inches)

        // ---------- Debug ----------
        public static boolean HOLD_DEBUG_TELEMETRY = true;       // Show hold error/speed/heading numbers (graphable in Dashboard)

        // =====================================================================
        // 3. LIMELIGHT / APRILTAG DISTANCE + YAW ALIGNMENT
        // =====================================================================
        public static int APRILTAG_PIPELINE = 0;                 // Limelight pipeline index
        public static long LIMELIGHT_MAX_RESULT_AGE_MS = 500;    // Reject stale camera results
        public static double LIMELIGHT_YAW_OFFSET_DEG = 0.0;     // Correct camera-to-robot yaw mounting offset (subtracted from tx)

        public static boolean ENABLE_APRILTAG_AUTO_ALIGN = true; // A toggles yaw-only alignment to the closest outer tag
        public static double ALIGN_YAW_KP = 0.03;
        public static double ALIGN_MIN_TURN = 0.10;
        public static double ALIGN_MAX_TURN = 0.50;
        public static double ALIGN_YAW_TOLERANCE_DEG = 5.0;
        public static long ALIGN_TIMEOUT_MS = 6000;
        public static double ALIGN_LIGHT_MAX_ERROR_DEG = 15.0;   // Yaw error in degrees corresponding to Red (0% aligned)
        // Flip this if the robot turns AWAY from the tag when A is pressed. (Test with wheels off the ground first.)
        public static boolean ALIGN_REVERSE_TURN = false;
        // If the tag drops out during alignment, stand still this long before giving up. 0 = cancel immediately.
        public static long ALIGN_TAG_LOST_GRACE_MS = 500;

        // =====================================================================
        // 4. DRIVETRAIN & FIELD-CENTRIC DRIVING
        // =====================================================================
        public static boolean FIELD_CENTRIC = true;            // True = swerve style (stick direction relative to field), False = robot-centric
        public static double STICK_DEADZONE = 0.05;            // Movement deadzone used to shape manual drive commands
        public static boolean REVERSE_HEADING = false;         // Flip heading direction if field drive moves wrong way after turning
        public static boolean REVERSE_STRAFE_STICK = false;    // Flip left stick X direction if strafing is backwards
        public static boolean INVERT_FORWARD = false;          // True = opposite end of robot is front (flips forward & strafe commands together)
        public static boolean REVERSE_DRIVE_FORWARD = false;   // Flip forward / backward driving commands
        public static boolean REVERSE_DRIVE_TURN = false;      // Flip clockwise / counter-clockwise turning commands
        public static boolean REVERSE_FRONT_LEFT = true;       // Flip rotation direction of Front Left drive motor
        public static boolean REVERSE_FRONT_RIGHT = false;     // Flip rotation direction of Front Right drive motor
        public static boolean REVERSE_BACK_LEFT = true;        // Flip rotation direction of Back Left drive motor
        public static boolean REVERSE_BACK_RIGHT = false;      // Flip rotation direction of Back Right drive motor

        // =====================================================================
        // 5. MATCH SETUP & INITIAL ROBOT POSE
        // =====================================================================
        public static boolean RED_ALLIANCE = true;             // Default alliance selection (True = RED, False = BLUE)
        public static double START_X_IN = 0.0;                 // Initial X coordinate in inches for Pinpoint pose reset
        public static double START_Y_IN = 0.0;                 // Initial Y coordinate in inches for Pinpoint pose reset
        public static double START_HEADING_DEG = 0.0;          // Initial heading in degrees for Pinpoint pose reset

        // =====================================================================
        // 6. PINPOINT ODOMETRY & MISC HARDWARE
        // =====================================================================
        // MEASURE THESE. Wrong pod offsets make rotation look like X/Y movement, which can make the
        // position hold run away when the robot is pushed hard enough to spin.
        public static double PINPOINT_X_POD_OFFSET_IN = -0.42186767; // Pedro Pathing tuner value, inches; left is positive
        public static double PINPOINT_Y_POD_OFFSET_IN = -1.0028966;  // Pedro Pathing tuner value, inches; forward is positive
        public static boolean REVERSE_X_ENCODER = false;       // Reverse X pod encoder counting direction
        public static boolean REVERSE_Y_ENCODER = false;       // Reverse Y pod encoder counting direction
        // Off 0.0 | Red 0.277 | Orange 0.333 | Yellow 0.388 | Sage 0.444 | Green 0.500 | Azure 0.555 | Blue 0.611 | Indigo 0.666 | Violet 0.722 | White 1.0
        public static double RGB_LIGHT_POSITION = 0.555;       // Preset servo position for electric blue indicator color (#4BB4CB)
        public static long ALLIANCE_SHOW_DURATION_MS = 1500;   // Hold duration in ms to display selected alliance color (Red/Blue) when changed in init
        public static long INIT_BLINK_INTERVAL_MS = 1000;      // Quick blink interval in ms for blue light during init
        public static long TELEOP_BLINK_INTERVAL_MS = 2000;    // Blink interval in ms for blue light during normal TeleOp
        public static double END_GAME_PARK_WARNING_SEC = 5.0;  // Seconds before end of match (120s total) to trigger park warning light cycle
        public static long PARK_WARNING_STROBE_MS = 70;        // Strobe color cycle step interval in ms for park alert

        // =====================================================================
        // 7. HARDWARE CONFIGURATION NAMES (ROBOT CONFIG)
        // =====================================================================
        public static String FRONT_LEFT_NAME = "front_left";   // Hardware configuration name for Front Left drive motor
        // Preserve the original project's right-side mapping: the Robot Configuration names
        // for the physical right-side motors are intentionally crossed in this robot's setup.
        public static String FRONT_RIGHT_NAME = "back_right";  // Hardware configuration name mapped to physical Front Right
        public static String BACK_LEFT_NAME = "back_left";     // Hardware configuration name for Back Left drive motor
        public static String BACK_RIGHT_NAME = "front_right";  // Hardware configuration name mapped to physical Back Right
        public static String PINPOINT_NAME = "pinpoint";       // Hardware configuration name for goBILDA Pinpoint Odometry Computer
        public static String LIMELIGHT_NAME = "limelight";     // Hardware configuration name for Limelight 3A vision sensor
        public static String RGB_LIGHT_NAME = "rgb_light";     // Hardware configuration name for goBILDA RGB Indicator Light (Servo)
        public static String INTAKE_NAME = "intake";           // Hardware configuration name for Intake motor
        public static String SHOOTER_NAME = "shooter";         // Hardware configuration name for Shooter motor
        public static String SERVO_NAME = "servo";             // Hardware configuration name for tuneable custom Servo
    }

    // ---------- Hardware Devices ----------
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor intake;
    private DcMotorEx shooter;
    private Servo customServo;
    private Servo flowerServo;
    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;
    private VoltageSensor batteryVoltageSensor;
    private Servo rgbLight;
    private double lastRgbPosition = -1.0;

    // ---------- Motor & Actuator Caching for Bus & Power Efficiency ----------
    private double lastCustomServoPos = -999;
    private double lastIntakePower = -999;

    // ---------- Tuneable Servo State & Speed Ramping ----------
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
    private double latestTargetDistanceIn = 0.0; // Live camera-to-selected-tag 3D range

    // ---------- Shooter tag-loss grace state ----------
    private double lastTagShooterVelocity = 0.0; // Last velocity commanded from a valid tag reading
    private long lastShooterTagSeenMs = 0L;      // When a valid tag reading last updated it
    private String shooterTagState = "OFF";

    // ---------- Shooter PIDF change detection (NaN forces the first apply) ----------
    private double lastPidfP = Double.NaN, lastPidfI = Double.NaN, lastPidfD = Double.NaN, lastPidfF = Double.NaN;

    // ---------- Battery Voltage Throttling ----------
    private double cachedBatteryVoltage = 12.0;
    private long lastVoltageReadMs = 0;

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

    // ---------- Drivetrain ownership ----------
    // Routines only create commands. applyDriveCommand() is the sole drivetrain writer in the main loop.
    private enum DriveOwner { DRIVER, WHEEL_TEST, APRILTAG_ALIGN, HOLD_DELAY, POSITION_HOLD, STOPPED }
    private DriveOwner currentDriveOwner = DriveOwner.STOPPED;

    private static final class DriveCommand {
        final DriveOwner owner;
        final double forward;
        final double strafeRight;
        final double turn;
        final boolean directWheelPowers;
        final double frontLeftPower;
        final double frontRightPower;
        final double backLeftPower;
        final double backRightPower;

        DriveCommand(DriveOwner owner, double forward, double strafeRight, double turn) {
            this.owner = owner;
            this.forward = forward;
            this.strafeRight = strafeRight;
            this.turn = turn;
            this.directWheelPowers = false;
            this.frontLeftPower = 0.0;
            this.frontRightPower = 0.0;
            this.backLeftPower = 0.0;
            this.backRightPower = 0.0;
        }

        DriveCommand(DriveOwner owner, double frontLeftPower, double frontRightPower,
                     double backLeftPower, double backRightPower) {
            this.owner = owner;
            this.forward = 0.0;
            this.strafeRight = 0.0;
            this.turn = 0.0;
            this.directWheelPowers = true;
            this.frontLeftPower = frontLeftPower;
            this.frontRightPower = frontRightPower;
            this.backLeftPower = backLeftPower;
            this.backRightPower = backRightPower;
        }

        static DriveCommand stop() {
            return new DriveCommand(DriveOwner.STOPPED, 0.0, 0.0, 0.0);
        }

        static DriveCommand holdDelay() {
            // Zero motor command while the release-position hold is pending.
            return new DriveCommand(DriveOwner.HOLD_DELAY, 0.0, 0.0, 0.0);
        }
    }

    private double lastAppliedFL = 0.0;
    private double lastAppliedFR = 0.0;
    private double lastAppliedBL = 0.0;
    private double lastAppliedBR = 0.0;

    // ---------- OpMode State Variables ----------
    private boolean autoAlignActive = false;
    private boolean previousA = false, previousB = false, previousY = false, previousX = false;
    private boolean previousOptions = false, previousInitX = false, previousDpadLeft = false;
    private boolean previousDpadUp = false, previousDpadDown = false;

    private double fieldHeadingOffsetDeg = 0.0;

    // ---------- Pinpoint Translation-Hold Controller State ----------
    private boolean translationHoldActive = false;
    private boolean holdEngagePending = false;
    private long holdEngageStartMs = 0;
    private double translationHoldTargetXIn = 0.0;
    private double translationHoldTargetYIn = 0.0;
    private double translationHoldLastXIn = 0.0;
    private double translationHoldLastYIn = 0.0;
    private long translationHoldLastUpdateMs = 0;
    private double translationHoldVelocityXIPS = 0.0;
    private double translationHoldVelocityYIPS = 0.0;
    private double translationHoldErrorXIn = 0.0; // field X error
    private double translationHoldErrorYIn = 0.0; // field Y error
    private double translationHoldRobotErrorForwardIn = 0.0;
    private double translationHoldRobotErrorRightIn = 0.0;
    private double translationHoldPowerX = 0.0; // robot-forward correction
    private double translationHoldPowerY = 0.0; // robot-right correction
    private double holdHeadingTargetDeg = 0.0;
    private double holdHeadingErrorDeg = 0.0;
    private double holdHeadingTurnPower = 0.0;
    private boolean holdErrorClamped = false;

    private double lastXOffset = Double.NaN, lastYOffset = Double.NaN;
    private boolean lastXEncoderRev = false, lastYEncoderRev = false;
    private int lastLimelightPipeline = -1;

    private String assistStatus = "READY";
    private long statusHoldUntilMs = 0;
    private String tagDebug = "";
    private boolean alignTagSeen = false;
    private long lastAlignTagSeenMs = 0L;
    private long alignStartMs = 0;
    private String alignDebug = "";

    private boolean lockedRed = true;
    private boolean lastInitRedAlliance = true;
    private long allianceShowStartMs = 0;

    /** Robot heading in degrees (counter-clockwise positive), flipped if REVERSE_HEADING is on. */
    private double headingDeg() {
        if (pinpoint == null) return 0.0;
        double h = pinpoint.getHeading(AngleUnit.DEGREES);
        return Config.REVERSE_HEADING ? -h : h;
    }

    @Override
    public void runOpMode() {
        Config.FIELD_CENTRIC = true; // Dashboard values stay until the app restarts, so always start in field-centric
        initializeHardware();
        configurePinpoint();

        lastInitRedAlliance = Config.RED_ALLIANCE;
        allianceShowStartMs = System.currentTimeMillis();

        if (limelight != null) {
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(Config.APRILTAG_PIPELINE);
            limelight.start();
            lastLimelightPipeline = Config.APRILTAG_PIPELINE;
        }

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);

        fieldHeadingOffsetDeg = Config.START_HEADING_DEG;

        // ---------- INIT LOOP ----------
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

            updatePinpointConfigIfNeeded();
            updateLimelightConfigIfNeeded();
            updateShooterPidfIfNeeded();
            updateInitIndicatorLight(now);
            updateFlowerServo(now);
            if (pinpoint != null) {
                pinpoint.update();
            }

            updateInitTelemetry();
            sleep(20);
        }

        // Lock the field-centric zero once, at the end of INIT.
        // Do not continuously chase the sensor heading during INIT.
        if (pinpoint != null) {
            pinpoint.update();
            fieldHeadingOffsetDeg = headingDeg();
        } else {
            fieldHeadingOffsetDeg = Config.START_HEADING_DEG;
        }

        lockedRed = Config.RED_ALLIANCE;

        // Treat any button still held when START is pressed as "already pressed" so a held
        // Square / Cross / Triangle / Options does not fire as a fresh press on the first loop.
        syncButtonStates();

        long teleOpStartMs = System.currentTimeMillis();

        // ---------- MAIN LOOP ----------
        while (opModeIsActive()) {
            long now = System.currentTimeMillis();

            updatePinpointConfigIfNeeded();
            updateLimelightConfigIfNeeded();
            updateShooterPidfIfNeeded();
            updateCustomServo(now);
            updateFlowerServo(now);

            double robotX = 0.0, robotY = 0.0, robotHeadingDeg = 0.0;
            if (pinpoint != null) {
                pinpoint.update();
                robotX = pinpoint.getPosX(DistanceUnit.INCH);
                robotY = pinpoint.getPosY(DistanceUnit.INCH);
                robotHeadingDeg = headingDeg();
            }

            handleButtons(now);

            runIntake();

            // Read the closest outer tag of the locked alliance before calculating shooter velocity.
            TagView tagView = readAprilTags();
            runShooter(now, tagView);

            double matchTimeRemainingSec = 120.0 - ((now - teleOpStartMs) / 1000.0);
            updateTeleOpIndicatorLight(now, matchTimeRemainingSec, tagView);

            // Select a single owner, then write all four drive motors exactly once this loop.
            DriveCommand driveCommand = updateDriveControl(robotHeadingDeg, now, tagView);
            currentDriveOwner = driveCommand.owner;
            applyDriveCommand(driveCommand);

            if ((currentDriveOwner == DriveOwner.DRIVER || currentDriveOwner == DriveOwner.WHEEL_TEST)
                    && !assistStatus.equals("HEADING RE-ZEROED") && now >= statusHoldUntilMs) {
                assistStatus = currentDriveOwner == DriveOwner.WHEEL_TEST ? "WHEEL TEST" : "MANUAL DRIVE";
            } else if (currentDriveOwner == DriveOwner.STOPPED
                    && !assistStatus.equals("HEADING RE-ZEROED") && now >= statusHoldUntilMs) {
                assistStatus = "READY";
            }

            updateTelemetry(robotX, robotY, robotHeadingDeg, tagView);
            idle();
        }

        // ---------- SHUTDOWN ----------
        stopDrive();
        if (intake != null) intake.setPower(0.0);
        if (shooter != null) shooter.setPower(0.0);
        if (limelight != null) limelight.stop();
    }

    // =====================================================================
    // SETUP
    // =====================================================================

    // goBILDA RGB indicator servo position presets
    private static final double COLOR_OFF_POS = 0.0;
    private static final double COLOR_RED_POS = 0.277;
    private static final double COLOR_ORANGE_POS = 0.333;
    private static final double COLOR_YELLOW_POS = 0.388;
    private static final double COLOR_GREEN_POS = 0.500;
    private static final double COLOR_BLUE_POS = 0.611;

    // Eyecatching multi-color cycle for end-of-match park warning
    private static final double[] PARK_WARNING_COLORS = {
            COLOR_RED_POS,     // Red
            COLOR_ORANGE_POS,  // Orange
            COLOR_YELLOW_POS,  // Yellow
            COLOR_GREEN_POS,   // Green
            0.555,             // Azure
            0.722,             // Violet
            1.000              // White
    };

    /** Interval values come from Dashboard, so never let one be zero (it is used as a divisor). */
    private static long safeInterval(long ms) {
        return Math.max(1L, ms);
    }

    private void setIndicatorLightPosition(double position) {
        if (rgbLight == null) return;

        double safePosition = clip(position, 0.0, 1.0);
        if (Math.abs(safePosition - lastRgbPosition) >= 0.0001) {
            rgbLight.setPosition(safePosition);
            lastRgbPosition = safePosition;
        }
    }

    /**
     * Updates indicator light during INIT phase:
     * - Displays selected alliance color (Solid Red or Solid Blue) for a short period
     *   whenever alliance selection is initialized or toggled.
     * - Otherwise, displays a quick blinking blue color.
     */
    private void updateInitIndicatorLight(long now) {
        if (rgbLight == null) return;

        if (now - allianceShowStartMs < Config.ALLIANCE_SHOW_DURATION_MS) {
            double allianceColor = Config.RED_ALLIANCE ? COLOR_RED_POS : COLOR_BLUE_POS;
            setIndicatorLightPosition(allianceColor);
        } else {
            boolean blinkOn = ((now / safeInterval(Config.INIT_BLINK_INTERVAL_MS)) % 2) == 0;
            double blueColor = Config.RGB_LIGHT_POSITION > 0 ? Config.RGB_LIGHT_POSITION : COLOR_BLUE_POS;
            setIndicatorLightPosition(blinkOn ? blueColor : COLOR_OFF_POS);
        }
    }

    /**
     * Updates indicator light during TeleOp phase:
     * 1. At set time before end of match: eyecatching rapid color cycle to alert driver to park.
     * 2. Auto-align active: smooth transition from Red (0% aligned) through Orange/Yellow to Green (100% aligned).
     * 3. Otherwise: blinks solid blue color.
     */
    private void updateTeleOpIndicatorLight(long now, double matchTimeRemainingSec, TagView tagView) {
        if (rgbLight == null) return;

        // 1. End of match park alert
        if (matchTimeRemainingSec <= Config.END_GAME_PARK_WARNING_SEC && matchTimeRemainingSec >= -10.0) {
            int colorIndex = (int) ((now / safeInterval(Config.PARK_WARNING_STROBE_MS)) % PARK_WARNING_COLORS.length);
            setIndicatorLightPosition(PARK_WARNING_COLORS[colorIndex]);
            return;
        }

        // 2. Auto-align to outer tag color transition (Red -> Orange -> Yellow -> Green)
        if (autoAlignActive) {
            double progress = 0.0;
            if (tagView != null && alignTagSeen) {
                double effectiveYawErrDeg = Math.abs(tagView.yawErrorDeg);

                double maxErr = Math.max(Config.ALIGN_YAW_TOLERANCE_DEG + 0.1, Config.ALIGN_LIGHT_MAX_ERROR_DEG);
                double minErr = Config.ALIGN_YAW_TOLERANCE_DEG;

                // 0.0 when error >= maxErr (Red), 1.0 when error <= minErr (Green)
                progress = 1.0 - clip((effectiveYawErrDeg - minErr) / (maxErr - minErr), 0.0, 1.0);
            }

            double alignColorPos = COLOR_RED_POS + progress * (COLOR_GREEN_POS - COLOR_RED_POS);
            setIndicatorLightPosition(alignColorPos);
            return;
        }

        // 3. Normal driving mode: blinking blue
        boolean blinkOn = ((now / safeInterval(Config.TELEOP_BLINK_INTERVAL_MS)) % 2) == 0;
        double blueColor = Config.RGB_LIGHT_POSITION > 0 ? Config.RGB_LIGHT_POSITION : COLOR_BLUE_POS;
        setIndicatorLightPosition(blinkOn ? blueColor : COLOR_OFF_POS);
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
            customServo = hardwareMap.get(Servo.class, Config.SERVO_NAME);
            targetServoAngleDeg = Config.SERVO_ANGLE_POS1_DEG;
            currentServoAngleDeg = Config.SERVO_ANGLE_POS1_DEG;
            currentServoVelocityDegPerSec = 0.0;
        } catch (Exception e) {
            customServo = null;
        }

        try {
            flowerServo = hardwareMap.get(Servo.class, Config.FLOWER_SERVO_NAME);
            flowerPreset = clipFlowerPreset(Config.FLOWER_START_PRESET);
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
            updateShooterPidfIfNeeded(); // First call always applies (cached values start as NaN)
        } catch (Exception e) {
            shooter = null;
        }
    }

    /** Applies shooter PIDF only when a Dashboard value changed, so edits take effect live. */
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

        // Set the configured starting pose first.
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, Config.START_X_IN, Config.START_Y_IN,
                AngleUnit.DEGREES, Config.START_HEADING_DEG));

        // A bad Pinpoint gyro zero-offset can make heading drift while stationary.
        // The robot MUST remain completely still during this calibration.
        pinpoint.recalibrateIMU();
        sleep(400); // goBILDA specifies approximately 250 ms; allow a little margin.
        pinpoint.update();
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

    private void updateLimelightConfigIfNeeded() {
        if (limelight == null) return;
        if (Config.APRILTAG_PIPELINE != lastLimelightPipeline) {
            limelight.pipelineSwitch(Config.APRILTAG_PIPELINE);
            lastLimelightPipeline = Config.APRILTAG_PIPELINE;
        }
    }

    /**
     * Updates tuneable servo position with smooth speed limiting, acceleration/deceleration ramping,
     * and tunable auto-return timer.
     */
    private void updateCustomServo(long now) {
        if (customServo == null || !Config.SERVO_ENABLED) return;

        if (lastServoUpdateMs == 0) {
            lastServoUpdateMs = now;
            return;
        }

        double dtSec = (now - lastServoUpdateMs) / 1000.0;
        lastServoUpdateMs = now;

        if (dtSec <= 0.0) return;

        // Auto-return timer check when servo is holding Position 2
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
            // Instant hardware max speed
            currentServoAngleDeg = targetServoAngleDeg;
            currentServoVelocityDegPerSec = 0.0;
        } else {
            double maxSpeed = Config.SERVO_SPEED_DEG_PER_SEC;

            // Deceleration ramp: smooth slowdown as servo approaches target angle
            if (Config.SERVO_RAMP_DECEL_DISTANCE_DEG > 0.0 && distanceRemaining < Config.SERVO_RAMP_DECEL_DISTANCE_DEG) {
                double decelRamp = distanceRemaining / Config.SERVO_RAMP_DECEL_DISTANCE_DEG;
                maxSpeed = Math.max(10.0, maxSpeed * decelRamp);
            }

            // Acceleration ramp: limit velocity change by acceleration limit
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
        if (Config.REVERSE_SERVO) {
            normPos = 1.0 - normPos;
        }

        // Caching: Only call hardware setPosition if position changed to save bus traffic & power
        if (Math.abs(normPos - lastCustomServoPos) >= 0.0005) {
            customServo.setPosition(normPos);
            lastCustomServoPos = normPos;
        }
    }

    /** Keep the preset index within the three supported Flower positions. */
    private static int clipFlowerPreset(int preset) {
        return Math.max(1, Math.min(3, preset));
    }

    /** Convert the selected Dashboard preset to a safe final Servo output position. */
    private double getFlowerPresetOutputPosition(int preset) {
        double position;
        switch (clipFlowerPreset(preset)) {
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

        // FTC Servo positions must remain in [0, 1]. Reverse before applying the final travel limits.
        position = clip(position, 0.0, 1.0);
        if (Config.FLOWER_REVERSE) {
            position = 1.0 - position;
        }

        double minPosition = clip(Math.min(Config.FLOWER_MIN_POSITION, Config.FLOWER_MAX_POSITION), 0.0, 1.0);
        double maxPosition = clip(Math.max(Config.FLOWER_MIN_POSITION, Config.FLOWER_MAX_POSITION), 0.0, 1.0);
        return clip(position, minPosition, maxPosition);
    }

    /**
     * Apply the selected Flower preset. When enabled, FTC Dashboard edits to the preset values
     * are followed live because the target is recalculated every loop.
     */
    private void updateFlowerServo(long now) {
        if (flowerServo == null || !Config.FLOWER_ENABLED) return;

        flowerTargetPosition = getFlowerPresetOutputPosition(flowerPreset);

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

        // Reset the speed profile if the target reverses direction.
        if (direction != 0 && lastFlowerMoveDirection != 0 && direction != lastFlowerMoveDirection) {
            flowerCurrentSpeed = 0.0;
        }
        if (direction != 0) lastFlowerMoveDirection = direction;

        if (direction == 0) {
            flowerCurrentPosition = flowerTargetPosition;
            flowerCurrentSpeed = 0.0;
            lastFlowerMoveDirection = 0;
        } else if (Config.FLOWER_MAX_SPEED_PER_SEC <= 0.0) {
            // Default behavior: command the preset directly and let the servo's own controller move it.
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

    /** Select one of the three Flower presets. The servo holds this position until another preset is selected. */
    private void selectFlowerPreset(int preset) {
        flowerPreset = clipFlowerPreset(preset);
        flowerTargetPosition = getFlowerPresetOutputPosition(flowerPreset);
    }

    // =====================================================================
    // INPUT
    // =====================================================================

    /** Marks every tracked button as "currently held" so only NEW presses register afterwards. */
    private void syncButtonStates() {
        previousA = gamepad1.a;
        previousB = gamepad1.b;
        previousY = gamepad1.y;
        previousX = gamepad1.x;
        previousDpadUp = gamepad1.dpad_up;
        previousDpadDown = gamepad1.dpad_down;
        previousDpadLeft = gamepad1.dpad_left;
        previousOptions = gamepad1.options || gamepad1.back;
    }

    private void handleButtons(long now) {
        boolean pressedA = gamepad1.a && !previousA;
        boolean pressedB = gamepad1.b && !previousB;
        boolean pressedY = gamepad1.y && !previousY;
        boolean pressedX = gamepad1.x && !previousX;
        boolean pressedDpadUp = gamepad1.dpad_up && !previousDpadUp;
        boolean pressedDpadDown = gamepad1.dpad_down && !previousDpadDown;
        boolean optionsHeld = gamepad1.options || gamepad1.back;
        boolean pressedOptions = optionsHeld && !previousOptions;

        if (pressedA) {
            if (autoAlignActive) {
                cancelAssist("ALIGN CANCELLED");
            } else if (!Config.ENABLE_APRILTAG_AUTO_ALIGN) {
                assistStatus = "ALIGN DISABLED (Config)";
            } else if (limelight == null) {
                assistStatus = "NO LIMELIGHT";
            } else {
                disableTranslationHold();
                autoAlignActive = true;
                alignTagSeen = false;
                lastAlignTagSeenMs = 0L;
                alignStartMs = now;
                assistStatus = "LOOKING FOR OUTER TAG (YAW)";
            }
        }

        if (pressedX) {
            // X remains the feeder servo's dedicated two-position toggle.
            servoStatePos1 = !servoStatePos1;
            if (!servoStatePos1) {
                servoPos2StartMs = now;
                servoTimerActive = true;
            } else {
                servoTimerActive = false;
                servoPos2StartMs = 0;
            }
        }

        // Flower presets: B = Position 3; D-pad Up/Down = Positions 1/2.
        // R1 + D-pad remains reserved for the single-wheel test and suppresses Flower commands.
        if (pressedB) {
            selectFlowerPreset(3);
        }
        if (!gamepad1.right_bumper) {
            if (pressedDpadUp) {
                selectFlowerPreset(1);
            } else if (pressedDpadDown) {
                selectFlowerPreset(2);
            }
        }

        if (pressedY || pressedOptions) {
            if (pinpoint != null) fieldHeadingOffsetDeg = headingDeg();
            assistStatus = "HEADING RE-ZEROED";
            statusHoldUntilMs = now + 1500;
        } else if (!gamepad1.y && !optionsHeld && assistStatus.equals("HEADING RE-ZEROED") && now >= statusHoldUntilMs) {
            assistStatus = "READY";
        }

        boolean pressedDpadLeft = gamepad1.dpad_left && !previousDpadLeft;
        if (!gamepad1.right_bumper && pressedDpadLeft) {
            Config.FIELD_CENTRIC = !Config.FIELD_CENTRIC;
            assistStatus = Config.FIELD_CENTRIC ? "FIELD-CENTRIC ON" : "ROBOT-CENTRIC ON";
        }

        previousA = gamepad1.a;
        previousB = gamepad1.b;
        previousY = gamepad1.y;
        previousX = gamepad1.x;
        previousDpadUp = gamepad1.dpad_up;
        previousDpadDown = gamepad1.dpad_down;
        previousDpadLeft = gamepad1.dpad_left;
        previousOptions = optionsHeld;
    }

    /** True for any intentional driver drive command, including the dedicated wheel-test chord. */
    private boolean isWheelTestCommand() {
        return gamepad1.right_bumper
                && (gamepad1.dpad_up || gamepad1.dpad_right || gamepad1.dpad_down || gamepad1.dpad_left);
    }

    /**
     * The ownership threshold is exactly the manual movement deadzone. Any stick value that
     * can produce a manual drive command therefore takes ownership before hold is evaluated.
     */
    private boolean hasManualStickInput() {
        // Use the exact same deadzone for ownership and movement. A stick value can never
        // disable the hold while simultaneously being ignored by the manual-drive mixer.
        double threshold = Math.max(0.0, Config.STICK_DEADZONE);
        return Math.abs(gamepad1.left_stick_x) > threshold
                || Math.abs(gamepad1.left_stick_y) > threshold
                || Math.abs(gamepad1.right_stick_x) > threshold;
    }

    private boolean hasManualDriveCommand() {
        return hasManualStickInput() || isWheelTestCommand();
    }

    /** Changes assist state only; it never writes drivetrain power. */
    private void cancelAssist(String reason) {
        autoAlignActive = false;
        disableTranslationHold();
        assistStatus = reason;
        statusHoldUntilMs = System.currentTimeMillis() + 4000;
    }

    /**
     * STRICT DRIVE OWNERSHIP:
     * 1) Any driver stick input or wheel-test command owns the drivetrain.
     * 2) An explicitly activated AprilTag alignment owns it only when driver input is absent.
     * 3) Pinpoint hold owns it only when driver input and alignment are both absent.
     * 4) Otherwise command zero.
     *
     * This method does not write motor power. It only returns the one command to apply.
     */
    private DriveCommand updateDriveControl(double robotHeadingDeg, long now, TagView tagView) {
        if (hasManualDriveCommand()) {
            if (autoAlignActive) {
                autoAlignActive = false;
                assistStatus = "MANUAL OVERRIDE";
                statusHoldUntilMs = now + 1000;
            }
            disableTranslationHold();
            return runManualDrive(robotHeadingDeg);
        }

        if (autoAlignActive) {
            disableTranslationHold();
            DriveCommand alignCommand = runAprilTagAlign(tagView, now);
            return autoAlignActive ? alignCommand : DriveCommand.stop();
        }

        if (Config.TRANSLATION_HOLD_ENABLED && pinpoint != null) {
            return runTranslationHold(now);
        }

        disableTranslationHold();
        return DriveCommand.stop();
    }

    /** Manual-only command generation. No hold calculation or hold output is possible here. */
    private DriveCommand runManualDrive(double robotHeadingDeg) {
        if (isWheelTestCommand()) {
            double power = 0.35;
            double fl = gamepad1.dpad_up ? power : 0.0;
            double fr = gamepad1.dpad_right ? power : 0.0;
            double bl = gamepad1.dpad_down ? power : 0.0;
            double br = gamepad1.dpad_left ? power : 0.0;
            return new DriveCommand(DriveOwner.WHEEL_TEST, fl, fr, bl, br);
        }

        double stickForward = Math.abs(gamepad1.left_stick_y) > Config.STICK_DEADZONE
                ? -gamepad1.left_stick_y : 0.0;
        double stickRight = Math.abs(gamepad1.left_stick_x) > Config.STICK_DEADZONE
                ? gamepad1.left_stick_x : 0.0;
        if (Config.REVERSE_STRAFE_STICK) stickRight = -stickRight;
        double turn = Math.abs(gamepad1.right_stick_x) > Config.STICK_DEADZONE
                ? gamepad1.right_stick_x : 0.0;

        double forward = stickForward;
        double strafeRight = stickRight;
        if (Config.FIELD_CENTRIC && pinpoint != null) {
            double rel = Math.toRadians(normalizeDegrees(robotHeadingDeg - fieldHeadingOffsetDeg));
            strafeRight = stickRight * Math.cos(rel) + stickForward * Math.sin(rel);
            forward = -stickRight * Math.sin(rel) + stickForward * Math.cos(rel);
        }

        return new DriveCommand(DriveOwner.DRIVER, forward, strafeRight, turn);
    }

    /**
     * Holds Pinpoint translation and, optionally, heading. This is called only by the drivetrain
     * arbiter after confirming that the driver has no active drive input and no assist owns drive.
     *
     * Both position error and velocity are calculated in the Pinpoint field X/Y frame. The resulting
     * correction vector is then rotated into robot-forward / robot-right coordinates. This avoids
     * assuming an undocumented frame for Pinpoint getVelX()/getVelY().
     */
    private DriveCommand runTranslationHold(long now) {
        if (!Config.TRANSLATION_HOLD_ENABLED || pinpoint == null) {
            disableTranslationHold();
            return DriveCommand.stop();
        }

        double currentX = pinpoint.getPosX(DistanceUnit.INCH);
        double currentY = pinpoint.getPosY(DistanceUnit.INCH);
        // Use Pinpoint's raw heading because its X/Y pose coordinates and heading share this frame.
        double poseHeadingDeg = pinpoint.getHeading(AngleUnit.DEGREES);

        if (!Double.isFinite(currentX) || !Double.isFinite(currentY) || !Double.isFinite(poseHeadingDeg)) {
            disableTranslationHold();
            return DriveCommand.stop();
        }

        if (!translationHoldActive) {
            captureTranslationHold(currentX, currentY, poseHeadingDeg, now);
        } else {
            updateHoldVelocity(currentX, currentY, now);
        }

        // Pinpoint field-frame position error: X+ is forward at heading 0, Y+ is left.
        translationHoldErrorXIn = translationHoldTargetXIn - currentX;
        translationHoldErrorYIn = translationHoldTargetYIn - currentY;

        // Bound the error vector to avoid commanding an unexpectedly large recovery after a
        // localization discontinuity. The stored target itself is never moved by this guard.
        double errorMagnitude = Math.hypot(translationHoldErrorXIn, translationHoldErrorYIn);
        double maxAllowedError = Math.max(1.0, Config.HOLD_MAX_ERROR_IN);
        holdErrorClamped = false;
        if (Config.HOLD_RUNAWAY_GUARD_ENABLED && errorMagnitude > maxAllowedError) {
            double scale = maxAllowedError / errorMagnitude;
            translationHoldErrorXIn *= scale;
            translationHoldErrorYIn *= scale;
            holdErrorClamped = true;
        }

        // Convert the field error to robot-forward / robot-right for telemetry and motor output.
        double headingRad = Math.toRadians(normalizeDegrees(poseHeadingDeg));
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);
        translationHoldRobotErrorForwardIn = translationHoldErrorXIn * cos
                + translationHoldErrorYIn * sin;
        translationHoldRobotErrorRightIn = translationHoldErrorXIn * sin
                - translationHoldErrorYIn * cos;

        // Small neutral dwell: the target was latched at the first neutral-input frame.
        // Keep motor output at zero during the dwell while continuing to measure velocity.
        // Any coast during this period is corrected back to the original release position.
        if (holdEngagePending) {
            long delayMs = Math.max(0L, Config.HOLD_ENGAGE_DELAY_MS);
            if (now - holdEngageStartMs < delayMs) {
                translationHoldPowerX = 0.0;
                translationHoldPowerY = 0.0;
                holdHeadingErrorDeg = 0.0;
                holdHeadingTurnPower = 0.0;
                return DriveCommand.holdDelay();
            }
            holdEngagePending = false;
        }

        // PD is calculated in the same field frame for BOTH axes.
        double correctionFieldX = calculateTranslationHoldPower(
                translationHoldErrorXIn, translationHoldVelocityXIPS);
        double correctionFieldY = calculateTranslationHoldPower(
                translationHoldErrorYIn, translationHoldVelocityYIPS);

        // Rotate the field-frame correction vector into robot-centric drive commands.
        double holdForward = correctionFieldX * cos + correctionFieldY * sin;
        double holdStrafeRight = correctionFieldX * sin - correctionFieldY * cos;
        translationHoldPowerX = holdForward;
        translationHoldPowerY = holdStrafeRight;

        // Heading hold is independent, but still runs only while every drive stick is neutral.
        holdHeadingErrorDeg = 0.0;
        holdHeadingTurnPower = 0.0;
        if (Config.HOLD_HEADING_ENABLED) {
            holdHeadingErrorDeg = normalizeDegrees(holdHeadingTargetDeg - poseHeadingDeg);
            if (Math.abs(holdHeadingErrorDeg) > Config.HOLD_HEADING_TOLERANCE_DEG) {
                double sign = Config.HOLD_HEADING_REVERSE ? 1.0 : -1.0;
                double maxTurn = clip(Config.HOLD_HEADING_MAX_TURN, 0.0, 1.0);
                holdHeadingTurnPower = clip(sign * holdHeadingErrorDeg * Config.HOLD_HEADING_KP,
                        -maxTurn, maxTurn);
            }
        }

        if (!Double.isFinite(holdForward) || !Double.isFinite(holdStrafeRight)
                || !Double.isFinite(holdHeadingTurnPower)) {
            disableTranslationHold();
            return DriveCommand.stop();
        }

        return new DriveCommand(DriveOwner.POSITION_HOLD,
                holdForward, holdStrafeRight, holdHeadingTurnPower);
    }

    /** Latches the current Pinpoint pose as the hold target. */
    private void captureTranslationHold(double currentX, double currentY, double poseHeadingDeg, long now) {
        translationHoldActive = true;
        translationHoldTargetXIn = currentX;
        translationHoldTargetYIn = currentY;
        translationHoldLastXIn = currentX;
        translationHoldLastYIn = currentY;
        translationHoldLastUpdateMs = now;
        translationHoldVelocityXIPS = 0.0;
        translationHoldVelocityYIPS = 0.0;
        holdHeadingTargetDeg = poseHeadingDeg;
        holdEngagePending = true;
        holdEngageStartMs = now;
    }

    /**
     * Estimates field-frame velocity from consecutive Pinpoint field positions. This guarantees
     * that the derivative term uses the same coordinate frame as the field-frame position error.
     */
    private void updateHoldVelocity(double currentX, double currentY, long now) {
        long elapsedMs = now - translationHoldLastUpdateMs;
        if (elapsedMs > 0 && elapsedMs <= 250) {
            double dtSec = elapsedMs / 1000.0;
            double rawVelocityX = clip((currentX - translationHoldLastXIn) / dtSec, -100.0, 100.0);
            double rawVelocityY = clip((currentY - translationHoldLastYIn) / dtSec, -100.0, 100.0);
            double alpha = clip(Config.HOLD_VELOCITY_FILTER_ALPHA, 0.01, 1.0);
            translationHoldVelocityXIPS += alpha * (rawVelocityX - translationHoldVelocityXIPS);
            translationHoldVelocityYIPS += alpha * (rawVelocityY - translationHoldVelocityYIPS);
        } else if (elapsedMs > 250) {
            // Ignore a long scheduling gap rather than manufacturing an unrealistic velocity spike.
            translationHoldVelocityXIPS = 0.0;
            translationHoldVelocityYIPS = 0.0;
        }

        translationHoldLastXIn = currentX;
        translationHoldLastYIn = currentY;
        translationHoldLastUpdateMs = now;
    }

    /** Calculates one axis correction in a common field frame using position error and velocity. */
    private double calculateTranslationHoldPower(double positionErrorIn, double velocityIPS) {
        double positionTolerance = Math.max(0.0, Config.HOLD_POSITION_TOLERANCE_IN);
        double velocityTolerance = Math.max(0.0, Config.HOLD_VELOCITY_TOLERANCE_IPS);

        if (Math.abs(positionErrorIn) <= positionTolerance
                && Math.abs(velocityIPS) <= velocityTolerance) {
            return 0.0;
        }

        double aggression = clip(Config.HOLD_AGGRESSION, 0.25, 2.5);
        double maxPower = clip(Config.HOLD_MAX_POWER, 0.01, 1.0);
        double minPower = clip(Config.HOLD_MIN_POWER, 0.0, maxPower);

        // Positive error commands motion toward target; positive velocity means moving in positive direction.
        // Damping opposes velocity: - velocityIPS * KD.
        double output = aggression * (positionErrorIn * Math.max(0.0, Config.HOLD_POSITION_KP)
                - velocityIPS * Math.max(0.0, Config.HOLD_VELOCITY_KD));

        // Keep the full PD result. When velocity is toward the target, the derivative term may
        // legitimately reverse the command to brake before crossing the target.

        output = clip(output, -maxPower, maxPower);

        // Apply minimum power floor only when driving TOWARD target to overcome drivetrain friction.
        boolean towardTarget = Math.abs(positionErrorIn) > positionTolerance
                && Math.signum(output) == Math.signum(positionErrorIn);
        if (towardTarget && Math.abs(output) > 0.001 && Math.abs(output) < minPower) {
            output = Math.copySign(minPower, output);
        }
        return output;
    }

    /** Clears the latched target so the next idle period captures a fresh position. */
    private void disableTranslationHold() {
        translationHoldActive = false;
        holdEngagePending = false;
        holdEngageStartMs = 0;
        translationHoldLastUpdateMs = 0;
        translationHoldVelocityXIPS = 0.0;
        translationHoldVelocityYIPS = 0.0;
        translationHoldErrorXIn = 0.0;
        translationHoldErrorYIn = 0.0;
        translationHoldRobotErrorForwardIn = 0.0;
        translationHoldRobotErrorRightIn = 0.0;
        translationHoldPowerX = 0.0;
        translationHoldPowerY = 0.0;
        holdHeadingErrorDeg = 0.0;
        holdHeadingTurnPower = 0.0;
    }

    /** The only drivetrain output point called during the active main loop. */
    private void applyDriveCommand(DriveCommand command) {
        // Last-line safety gate: even if a future caller selects the wrong mode, live driver
        // input replaces an automatic command before any motor receives power.
        if (hasManualDriveCommand()) {
            disableTranslationHold();
            command = runManualDrive(headingDeg());
            currentDriveOwner = command.owner;
        }

        if (command == null || command.directWheelPowers) {
            if (command == null) {
                setRobotDrive(0.0, 0.0, 0.0);
            } else {
                setMotorPowersDirect(command.frontLeftPower, command.frontRightPower,
                        command.backLeftPower, command.backRightPower);
            }
            return;
        }

        setRobotDrive(command.forward, command.strafeRight, command.turn);
    }

    /** One shared mecanum mixer for manual driving, AprilTag yaw control, and Pinpoint hold. */
    private void setRobotDrive(double forward, double strafeRight, double turn) {
        if (Config.INVERT_FORWARD) {
            forward = -forward;
            strafeRight = -strafeRight;
        }
        if (Config.REVERSE_DRIVE_FORWARD) forward = -forward;
        if (Config.REVERSE_DRIVE_TURN) turn = -turn;

        // Standard mecanum convention: +strafeRight moves the robot to its right; +turn rotates clockwise.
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
        lastAppliedFL = fl / max;
        lastAppliedFR = fr / max;
        lastAppliedBL = bl / max;
        lastAppliedBR = br / max;
        if (frontLeft != null) frontLeft.setPower(lastAppliedFL);
        if (frontRight != null) frontRight.setPower(lastAppliedFR);
        if (backLeft != null) backLeft.setPower(lastAppliedBL);
        if (backRight != null) backRight.setPower(lastAppliedBR);
    }

    private void runIntake() {
        if (intake == null) return;
        double targetPower = 0.0;
        if (gamepad1.left_bumper) {
            targetPower = -Config.INTAKE_OUT_POWER;
        } else if (gamepad1.left_trigger > Config.TRIGGER_THRESHOLD) {
            targetPower = Config.INTAKE_IN_POWER;
        }
        if (Math.abs(targetPower - lastIntakePower) >= 0.001) {
            intake.setPower(targetPower);
            lastIntakePower = targetPower;
        }
    }

    /**
     * Commands the shooter from the current outer-tag range, with false-loss protection.
     *
     *  - Fresh tag reading        -> follow the distance curve and remember that velocity.
     *  - Tag lost, within grace   -> hold the last known velocity.
     *  - Tag lost past the grace  -> shooter off (spins back up if the tag returns while R2 is held).
     *  - R2 released              -> forget the remembered velocity (never reuse a stale range).
     */
    private void runShooter(long now, TagView tag) {
        if (shooter == null) return;

        double requestedVelocity = 0.0;
        boolean shooterRequested = Config.SHOOTER_ENABLED
                && gamepad1.right_trigger > Config.TRIGGER_THRESHOLD;

        if (!shooterRequested) {
            lastTagShooterVelocity = 0.0;
            lastShooterTagSeenMs = 0L;
            shooterTagState = "OFF";
        } else if (!Config.SHOOTER_DISTANCE_CONTROL_ENABLED) {
            requestedVelocity = Math.max(0.0, Config.SHOOTER_MANUAL_VELOCITY);
            shooterTagState = "MANUAL VELOCITY";
        } else if (tag != null && Double.isFinite(tag.distanceIn) && tag.distanceIn > 0.0) {
            requestedVelocity = getShooterVelocityForDistance(tag.distanceIn);
            lastTagShooterVelocity = requestedVelocity;
            lastShooterTagSeenMs = now;
            shooterTagState = "TRACKING TAG #" + tag.tagId;
        } else if (lastTagShooterVelocity > 0.0) {
            long lostMs = now - lastShooterTagSeenMs;
            if (lostMs <= Math.max(0L, Config.SHOOTER_TAG_LOST_HOLD_MS)) {
                requestedVelocity = lastTagShooterVelocity; // False-loss grace: hold last velocity
                shooterTagState = "TAG LOST - HOLDING LAST VELOCITY (" + lostMs + " ms)";
            } else {
                lastTagShooterVelocity = 0.0; // Still lost after the grace period: kill the shooter
                shooterTagState = "TAG LOST - SHOOTER OFF";
            }
        } else {
            shooterTagState = lastShooterTagSeenMs > 0L ? "TAG LOST - SHOOTER OFF" : "WAITING FOR TAG";
        }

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
    }

    /**
     * Piecewise-linear interpolation through the three measured calibration points.
     * Distances below / above the measured range clamp to the first / last velocity.
     */
    private static double getShooterVelocityForDistance(double distanceIn) {
        double d1 = Config.SHOOTER_DISTANCE_1_IN;
        double d2 = Config.SHOOTER_DISTANCE_2_IN;
        double d3 = Config.SHOOTER_DISTANCE_3_IN;
        double v1 = Config.SHOOTER_VELOCITY_1_TPS;
        double v2 = Config.SHOOTER_VELOCITY_2_TPS;
        double v3 = Config.SHOOTER_VELOCITY_3_TPS;

        // Protect against accidental Dashboard edits that make the calibration distances invalid.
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
    // OUTER-TAG RANGE READING + YAW ALIGNMENT
    // =====================================================================

    private static class TagView {
        final int tagId;
        final double yawErrorDeg;
        final double distanceIn; // Full 3D camera-lens-to-tag distance

        TagView(int tagId, double yawErrorDeg, double distanceIn) {
            this.tagId = tagId;
            this.yawErrorDeg = yawErrorDeg;
            this.distanceIn = distanceIn;
        }
    }

    private int getOuterTagId1() {
        return lockedRed ? Config.RED_OUTER_TAG_ID_1 : Config.BLUE_OUTER_TAG_ID_1;
    }

    private int getOuterTagId2() {
        return lockedRed ? Config.RED_OUTER_TAG_ID_2 : Config.BLUE_OUTER_TAG_ID_2;
    }

    private boolean isSelectedOuterTag(int id) {
        return id >= 0 && (id == getOuterTagId1() || id == getOuterTagId2());
    }

    /**
     * Reads the outer tags of the locked alliance and returns the one closest to the camera
     * crosshair (smallest |tx|). Range comes from getTargetPoseCameraSpace(), so the measured
     * origin is the Limelight camera. Returns null whenever there is no usable fresh reading.
     */
    private TagView readAprilTags() {
        if (limelight == null) {
            tagDebug = "NO LIMELIGHT IN ROBOT CONFIG";
            latestTargetDistanceIn = 0.0;
            return null;
        }

        if (getOuterTagId1() < 0 && getOuterTagId2() < 0) {
            tagDebug = lockedRed
                    ? "SET RED_OUTER_TAG_ID_1/2 IN CONFIG"
                    : "SET BLUE_OUTER_TAG_ID_1/2 IN CONFIG";
            latestTargetDistanceIn = 0.0;
            return null;
        }

        LLResult result = limelight.getLatestResult();
        if (result == null) {
            tagDebug = "NO LIMELIGHT RESULT";
            latestTargetDistanceIn = 0.0;
            return null;
        }

        if (result.getPipelineIndex() != Config.APRILTAG_PIPELINE) {
            tagDebug = "WRONG PIPELINE: GOT " + result.getPipelineIndex()
                    + " / EXPECTED " + Config.APRILTAG_PIPELINE;
            latestTargetDistanceIn = 0.0;
            return null;
        }

        long resultAgeMs = limelight.getTimeSinceLastUpdate();
        if (resultAgeMs > Config.LIMELIGHT_MAX_RESULT_AGE_MS) {
            tagDebug = "STALE LIMELIGHT RESULT (" + resultAgeMs + " ms)";
            latestTargetDistanceIn = 0.0;
            return null;
        }

        if (!result.isValid()) {
            tagDebug = "NO VALID APRILTAG TARGET";
            latestTargetDistanceIn = 0.0;
            return null;
        }

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) {
            tagDebug = "NO FIDUCIAL RESULTS";
            latestTargetDistanceIn = 0.0;
            return null;
        }

        // Of the allowed outer tags, use the one closest to the crosshair.
        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            if (!isSelectedOuterTag(fiducial.getFiducialId())) continue;
            if (best == null
                    || Math.abs(fiducial.getTargetXDegrees()) < Math.abs(best.getTargetXDegrees())) {
                best = fiducial;
            }
        }

        if (best == null) {
            tagDebug = "WAITING FOR OUTER TAG #" + getOuterTagId1() + " / #" + getOuterTagId2();
            latestTargetDistanceIn = 0.0;
            return null;
        }

        int selectedTagId = best.getFiducialId();
        try {
            Pose3D cameraSpacePose = best.getTargetPoseCameraSpace();
            if (cameraSpacePose == null || cameraSpacePose.getPosition() == null) {
                tagDebug = "TAG #" + selectedTagId + " FOUND, BUT NO 3D CAMERA POSE";
                latestTargetDistanceIn = 0.0;
                return null;
            }

            Position p = cameraSpacePose.getPosition().toUnit(DistanceUnit.INCH);
            double x = p.x;
            double y = p.y;
            double z = p.z;
            double distanceIn = Math.sqrt(x * x + y * y + z * z);

            if (!Double.isFinite(distanceIn) || distanceIn <= 0.0) {
                tagDebug = "TAG #" + selectedTagId + " HAS INVALID 3D RANGE";
                latestTargetDistanceIn = 0.0;
                return null;
            }

            double yawErrorDeg = best.getTargetXDegrees() - Config.LIMELIGHT_YAW_OFFSET_DEG;
            latestTargetDistanceIn = distanceIn;
            tagDebug = String.format(Locale.US,
                    "TAG #%d | CAMERA RANGE %.2f in | CAM XYZ %.1f, %.1f, %.1f in | TX %+.1f deg",
                    selectedTagId, distanceIn, x, y, z, yawErrorDeg);
            return new TagView(selectedTagId, yawErrorDeg, distanceIn);
        } catch (Exception e) {
            tagDebug = "ERROR READING TAG #" + selectedTagId + " POSE";
            latestTargetDistanceIn = 0.0;
            return null;
        }
    }

    /** Yaw-only alignment to the same outer tag the shooter range calculation uses. */
    private DriveCommand runAprilTagAlign(TagView tag, long now) {
        if (now - alignStartMs > Config.ALIGN_TIMEOUT_MS) {
            cancelAssist("ALIGN TIMEOUT");
            return DriveCommand.stop();
        }

        if (tag == null) {
            if (!alignTagSeen) {
                assistStatus = "WAITING FOR OUTER TAG";
                if (now - alignStartMs > 3000) cancelAssist("OUTER TAG NOT FOUND");
            } else if (now - lastAlignTagSeenMs > Math.max(0L, Config.ALIGN_TAG_LOST_GRACE_MS)) {
                cancelAssist("TAG LOST");
            } else {
                // Short dropout: stand still instead of cancelling on a single missed frame.
                assistStatus = "TAG DROPOUT - HOLDING STILL";
            }
            return autoAlignActive
                    ? new DriveCommand(DriveOwner.APRILTAG_ALIGN, 0.0, 0.0, 0.0)
                    : DriveCommand.stop();
        }

        alignTagSeen = true;
        lastAlignTagSeenMs = now;
        double yawErrorDeg = tag.yawErrorDeg;

        if (Math.abs(yawErrorDeg) <= Config.ALIGN_YAW_TOLERANCE_DEG) {
            alignDebug = String.format(Locale.US,
                    "YAW ALIGNED | TAG #%d | TX %+.1f deg | RANGE %.1f in",
                    tag.tagId, yawErrorDeg, tag.distanceIn);
            assistStatus = "ALIGNED TO OUTER TAG #" + tag.tagId;
            return new DriveCommand(DriveOwner.APRILTAG_ALIGN, 0.0, 0.0, 0.0);
        }

        double turnSign = Config.ALIGN_REVERSE_TURN ? 1.0 : -1.0;
        double turn = clip(turnSign * yawErrorDeg * Config.ALIGN_YAW_KP,
                -Config.ALIGN_MAX_TURN, Config.ALIGN_MAX_TURN);
        double minTurn = Math.min(Math.max(0.0, Config.ALIGN_MIN_TURN), Config.ALIGN_MAX_TURN);
        if (Math.abs(turn) < minTurn) {
            turn = Math.copySign(minTurn, turn == 0.0 ? turnSign * yawErrorDeg : turn);
        }

        alignDebug = String.format(Locale.US,
                "YAW ALIGN | TAG #%d | TX %+.1f deg | TURN %+.2f",
                tag.tagId, yawErrorDeg, turn);
        assistStatus = "ALIGNING TO OUTER TAG #" + tag.tagId;
        return new DriveCommand(DriveOwner.APRILTAG_ALIGN, 0.0, 0.0, turn);
    }

    // =====================================================================
    // TELEMETRY
    // =====================================================================

    private void updateInitTelemetry() {
        double volts = getBatteryVoltage(System.currentTimeMillis());
        String voltStatus = volts < 11.5 ? "(CRITICAL LOW BATTERY!)" : (volts < 12.0 ? "(LOW BATTERY)" : "(GOOD)");

        telemetry.addLine("=== BIOBUZZ TELEOP (DEBUG) ===");
        telemetry.addData("Battery Voltage", "%.2f V %s", volts, voltStatus);
        telemetry.addData("Alliance", Config.RED_ALLIANCE ? "RED (cell tags 30-37)" : "BLUE (cell tags 38-45)");
        telemetry.addData("Drive mode", Config.FIELD_CENTRIC ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
        telemetry.addData("Outer Tag IDs", "RED #%d/#%d | BLUE #%d/#%d",
                Config.RED_OUTER_TAG_ID_1, Config.RED_OUTER_TAG_ID_2,
                Config.BLUE_OUTER_TAG_ID_1, Config.BLUE_OUTER_TAG_ID_2);
        telemetry.addData("Shooter tag-loss hold", "%d ms", Config.SHOOTER_TAG_LOST_HOLD_MS);
        telemetry.addData("Yaw Align (Cross/A)", Config.ENABLE_APRILTAG_AUTO_ALIGN ? "ENABLED" : "DISABLED");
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
        telemetry.addData("Custom Servo", customServo != null
                ? String.format(Locale.US, "%s (Name: '%s') | Timer: %s (%dms)",
                Config.SERVO_ENABLED ? "ENABLED" : "DISABLED", Config.SERVO_NAME,
                Config.SERVO_AUTO_TIMER_ENABLED ? "AUTO" : "MANUAL", Config.SERVO_TIMER_HOLD_MS)
                : "NOT FOUND (Name: '" + Config.SERVO_NAME + "')");
        telemetry.addData("Flower Servo", flowerServo != null
                ? String.format(Locale.US, "%s (Name: '%s') | Preset %d | Target %.3f",
                Config.FLOWER_ENABLED ? "ENABLED" : "DISABLED", Config.FLOWER_SERVO_NAME,
                flowerPreset, flowerTargetPosition)
                : "NOT FOUND (Name: '" + Config.FLOWER_SERVO_NAME + "')");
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
        telemetry.addLine("[L2] Intake IN | [L1] Intake OUT | [R2] Shooter (interpolated distance velocity)");
        telemetry.addLine("[Square/X] Toggle Alliance (Init) / Feeder Servo (TeleOp)");
        telemetry.addLine("[Cross/A] Yaw-align to closest outer tag | [Circle/B] Flower Position 3");
        telemetry.addLine("[D-pad Up/Down] Flower Positions 1/2 (unless R1 is held)");
        telemetry.addLine("[Triangle/Y / Options] Re-zero | [D-pad Left] Field/Robot | [R1 + D-pad] Wheel test");
        telemetry.addLine("Any drive-stick deflection gives the driver exclusive control; hold runs only at neutral.");
        telemetry.update();
    }

    private void updateTelemetry(double robotX, double robotY, double robotHeadingDeg, TagView tag) {
        double volts = getBatteryVoltage(System.currentTimeMillis());
        String voltStatus = volts < 11.5 ? "(CRITICAL LOW BATTERY!)" : (volts < 12.0 ? "(LOW BATTERY)" : "");

        long timerRemainingMs = (Config.SERVO_AUTO_TIMER_ENABLED && servoTimerActive && !servoStatePos1)
                ? Math.max(0, Config.SERVO_TIMER_HOLD_MS - (System.currentTimeMillis() - servoPos2StartMs))
                : 0;

        telemetry.addData("Mode", assistStatus);
        telemetry.addData("Drive Owner", currentDriveOwner);
        telemetry.addData("Drive Inputs", "LX %+.3f | LY %+.3f | RX %+.3f | Deadzone %.2f | wheelTest %s",
                gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x,
                Config.STICK_DEADZONE, isWheelTestCommand());
        telemetry.addData("Applied Motor Power", "FL %+.2f | FR %+.2f | BL %+.2f | BR %+.2f",
                lastAppliedFL, lastAppliedFR, lastAppliedBL, lastAppliedBR);
        telemetry.addData("Drive Motor Map", "FL=%s FR=%s BL=%s BR=%s",
                Config.FRONT_LEFT_NAME, Config.FRONT_RIGHT_NAME,
                Config.BACK_LEFT_NAME, Config.BACK_RIGHT_NAME);
        telemetry.addData("Battery", "%.2f V %s", volts, voltStatus);
        telemetry.addData("Drive", !Config.FIELD_CENTRIC ? "ROBOT-CENTRIC"
                : (pinpoint == null ? "FIELD-CENTRIC (NO PINPOINT - acting robot-centric)" : "FIELD-CENTRIC"));
        telemetry.addData("Heading vs Zero", "%.1f deg", normalizeDegrees(robotHeadingDeg - fieldHeadingOffsetDeg));
        telemetry.addData("Alliance", "%s", lockedRed ? "RED" : "BLUE");
        telemetry.addData("Pose", "X %5.1f | Y %5.1f | H %5.1f deg", robotX, robotY, robotHeadingDeg);
        telemetry.addData("Pinpoint Status / Hz", pinpoint != null
                ? String.format(Locale.US, "%s / %.0f Hz", pinpoint.getDeviceStatus(), pinpoint.getFrequency())
                : "NOT CONNECTED");
        telemetry.addData("Pod Directions", "X %s | Y %s",
                Config.REVERSE_X_ENCODER ? "REVERSED" : "FORWARD",
                Config.REVERSE_Y_ENCODER ? "REVERSED" : "FORWARD");
        telemetry.addData("Translation Hold", !Config.TRANSLATION_HOLD_ENABLED ? "DISABLED (CONFIG)"
                : (pinpoint == null ? "UNAVAILABLE (NO PINPOINT)"
                : (autoAlignActive ? "BYPASSED (APRILTAG ALIGN)"
                : (hasManualDriveCommand() ? "SUSPENDED (DRIVER INPUT)"
                : (holdEngagePending ? "PENDING - NEUTRAL DELAY"
                : (translationHoldActive ? "ACTIVE" : "ARMED - WAITING FOR NEUTRAL STICKS"))))));
        telemetry.addData("Hold Engage Delay", "%d ms", Config.HOLD_ENGAGE_DELAY_MS);
        if (translationHoldActive) {
            telemetry.addData("Hold Target", "X %.2f in | Y %.2f in | H %.1f deg",
                    translationHoldTargetXIn, translationHoldTargetYIn, holdHeadingTargetDeg);
            telemetry.addData("Hold Error Field X/Y", "%+.2f / %+.2f in",
                    translationHoldErrorXIn, translationHoldErrorYIn);
            telemetry.addData("Hold Error Robot F/R", "%+.2f / %+.2f in",
                    translationHoldRobotErrorForwardIn, translationHoldRobotErrorRightIn);
            telemetry.addData("Hold Power Fwd/Right", "%+.3f / %+.3f",
                    translationHoldPowerX, translationHoldPowerY);
            telemetry.addData("Hold Velocity Field X/Y", "%+.2f / %+.2f in/s (pose-derived)",
                    translationHoldVelocityXIPS, translationHoldVelocityYIPS);
            telemetry.addData("Hold Heading", Config.HOLD_HEADING_ENABLED
                    ? String.format(Locale.US, "target %.1f | err %+.1f deg | turn %+.2f",
                    holdHeadingTargetDeg, holdHeadingErrorDeg, holdHeadingTurnPower)
                    : "DISABLED");
            telemetry.addData("Hold Error Guard", holdErrorClamped ? "CLAMPING ERROR" : "NORMAL");
            if (Config.HOLD_DEBUG_TELEMETRY) {
                // Plain numbers so FTC Dashboard can graph them
                telemetry.addData("hold_err_in", Math.hypot(translationHoldErrorXIn, translationHoldErrorYIn));
                telemetry.addData("hold_speed_ips", Math.hypot(translationHoldVelocityXIPS, translationHoldVelocityYIPS));
                telemetry.addData("hold_heading_err_deg", holdHeadingErrorDeg);
            }
        }
        double actualVel = shooter != null ? shooter.getVelocity() : 0.0;
        double calculatedVelocity = tag != null
                ? getShooterVelocityForDistance(tag.distanceIn) : 0.0;
        telemetry.addData("Shooter", shooter != null
                ? String.format(Locale.US, "%s | Target %.0f t/s | Actual %.0f t/s | Range %.2f in | Curve %.0f t/s",
                currentShooterVelocity > 0.0 ? "RUNNING" : (gamepad1.right_trigger > Config.TRIGGER_THRESHOLD
                        ? "STOPPED (see Shooter Tag State)" : "OFF"),
                currentShooterVelocity, actualVel, latestTargetDistanceIn, calculatedVelocity)
                : "NOT FOUND (Name: '" + Config.SHOOTER_NAME + "')");
        telemetry.addData("Shooter Tag State", shooterTagState);
        telemetry.addData("Shooter Distance Mode", Config.SHOOTER_DISTANCE_CONTROL_ENABLED
                ? "INTERPOLATED / CLAMPED" : String.format(Locale.US, "FIXED %.0f t/s", Config.SHOOTER_MANUAL_VELOCITY));
        telemetry.addData("Feeder Servo", customServo != null
                ? String.format(Locale.US, "%s %s| Target %.1f deg | Actual %.1f deg",
                servoStatePos1 ? "POS 1" : "POS 2",
                (timerRemainingMs > 0 ? String.format(Locale.US, "(Timer: %.1fs) ", timerRemainingMs / 1000.0) : ""),
                targetServoAngleDeg, currentServoAngleDeg)
                : "None");
        telemetry.addData("Flower Servo", flowerServo != null
                ? String.format(Locale.US, "%s | Preset %d | Target %.3f | Commanded %.3f | Speed %.3f/s",
                Config.FLOWER_ENABLED ? "ENABLED" : "DISABLED",
                flowerPreset, flowerTargetPosition, flowerCurrentPosition, flowerCurrentSpeed)
                : "NOT FOUND (Name: '" + Config.FLOWER_SERVO_NAME + "')");
        telemetry.addData("Outer Tags (alliance)", "#%d / #%d", getOuterTagId1(), getOuterTagId2());
        telemetry.addData("Tag", tag != null
                ? String.format(Locale.US, "#%d | camera-to-tag %.2f in | tx %+.1f deg",
                tag.tagId, tag.distanceIn, tag.yawErrorDeg)
                : "None");
        telemetry.addData("Tag Debug", tagDebug);
        telemetry.addData("Align Debug", alignDebug);
        telemetry.update();
    }

    // =====================================================================
    // UTILITIES
    // =====================================================================

    private static double clip(double val, double low, double high) {
        return Math.max(low, Math.min(high, val));
    }

    private static double normalizeDegrees(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        return angle;
    }
}