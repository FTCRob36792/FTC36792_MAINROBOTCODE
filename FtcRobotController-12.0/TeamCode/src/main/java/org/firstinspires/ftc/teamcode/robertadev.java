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
import com.qualcomm.robotcore.hardware.Gamepad;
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
 * BIOBUZZ TeleOp (driver controls, Pinpoint hold, distance-interpolated shooter, status light)
 *
 * PS5 DualSense / FTC Gamepad 1 controls (standard FTC button fields):
 *  - Left stick: field-centric mecanum forward/back and strafe
 *  - Right stick X: robot rotation
 *  - Driver stick input has absolute drivetrain priority and never mixes with hold corrections
 *  - With all drive sticks neutral the robot brakes, then holds its stopped Pinpoint X/Y position and heading
 *  - Each loop selects one DriveCommand and writes the drivetrain exactly once
 *  - Position hold is bypassed while AprilTag alignment is active (alignment is currently disabled)
 *  - Cross (A): yaw-align to outer tag (DISABLED: ENABLE_APRILTAG_AUTO_ALIGN = false)
 *  - Square (X) during INIT: toggle RED / BLUE alliance
 *  - Square (X) during TeleOp: toggle feeder servo between positions 1 and 2
 *  - Circle (B) held: intake agitate (quarter turn OUT, then IN while held).
 *    If INTAKE_AGITATE_ENABLED = false, Circle (B) commands Flower servo Position 3 instead
 *  - D-pad Up / Down (without R1): command Flower servo Position 1 / Position 2
 *  - D-pad Right held (without R1): Flower agitate, only from Position 2 (low)
 *  - Triangle (Y) / Options: re-zero field heading
 *  - D-pad Left: toggle field-centric / robot-centric driving
 *  - R1 + D-pad: individual wheel test (takes priority over Flower D-pad commands)
 *  - L1: intake OUT (overrides agitate); L2: intake IN
 *  - R2: shooter ON (distance-interpolated encoder velocity from the outer tag)
 *
 * ---------------------------------------------------------------------------------------
 * STATUS LIGHT (TeleOp, highest priority first; timing in Config section 6B)
 *  - Gate up                        -> solid green
 *  - R2 held and shooter up to speed -> quick green blink
 *  - Otherwise                      -> idle blue blink
 *  - The end-of-match park warning is off (PARK_WARNING_ENABLED = false).
 * ---------------------------------------------------------------------------------------
 * SHOOTER TAG-LOSS GRACE
 *  - While R2 is held, the shooter follows the range to the closest outer tag.
 *  - If the tag drops out, the last known velocity is held for SHOOTER_TAG_LOST_HOLD_MS.
 *  - If the tag is still lost after that, the shooter is turned off.
 *  - If the tag comes back while R2 is still held, the shooter spins back up automatically.
 *  - Releasing R2 clears the remembered velocity, so a new press never reuses a stale range.
 * ---------------------------------------------------------------------------------------
 * POSITION + HEADING HOLD (all values live in Config section 2B, editable in FTC Dashboard)
 *  How it works: sticks neutral -> motors brake -> once the robot has stopped, its Pinpoint X/Y/heading become
 *  the target -> if it is pushed, a PD controller drives it back. Any stick input releases it instantly.
 *  1. Use the Pedro Pathing Pinpoint tuner X/Y pod offsets in inches (section 6). Wrong offsets make a rotation
 *     look like translation.
 *  2. Check directions first, with the robot on blocks. Set HOLD_POSITION_ENABLED = false, turn the robot by hand
 *     and release: if the wheels push it FURTHER away, flip HOLD_HEADING_REVERSE. Then set HOLD_POSITION_ENABLED
 *     = true and HOLD_HEADING_ENABLED = false, push it forward / sideways by hand and release: if it is pushed
 *     further away, flip HOLD_REVERSE_FORWARD / HOLD_REVERSE_STRAFE.
 *  3. Tune heading first (KP, then KD), then position. Graph hold_err_in, hold_speed_ips, hold_heading_err_deg.
 *  4. Push the robot, release, and watch it settle:
 *       - Overshoots / bounces  -> raise the matching KD, or lower KP / MAX_POWER
 *       - Too soft / sags       -> raise KP or MAX_POWER gradually
 *       - Chatters at rest      -> raise the matching tolerance or lower MIN_POWER / MIN_TURN
 *       - Overall response      -> adjust HOLD_AGGRESSION in small steps
 *  5. If the robot is shoved farther than HOLD_GIVE_UP_DISTANCE_IN it stops fighting and holds the new spot
 *     (telemetry counts these). Frequent give-ups usually mean a pod is lifting or the offsets are wrong.
 * ---------------------------------------------------------------------------------------
 */

@TeleOp(name = "ROBERTA DEV", group = "Tele-Op")
public class robertadev extends LinearOpMode {

    @com.acmerobotics.dashboard.config.Config
    public static class Config {
        // =====================================================================
        // 1. SHOOTER & FEEDER SUBSYSTEM
        // =====================================================================

        public static boolean AUTO_GATE_ENABLED = false;

        // ---------- Shooter motor control ----------
        public static boolean SHOOTER_ENABLED = true;
        public static boolean REVERSE_SHOOTER = false;
        public static boolean SHOOTER_DISTANCE_CONTROL_ENABLED = false;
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
        public static double SERVO_ANGLE_POS2_DEG = 120.0;
        public static double SERVO_ANGLE_MIN_DEG = 0.0;
        public static double SERVO_ANGLE_MAX_DEG = 180.0;
        public static double SERVO_SPEED_DEG_PER_SEC = 0.0;
        public static double SERVO_RAMP_ACCEL_DEG_SEC2 = 0.0;
        public static double SERVO_RAMP_DECEL_DISTANCE_DEG = 0.0;
        public static boolean SERVO_AUTO_TIMER_ENABLED = true;
        public static long SERVO_TIMER_HOLD_MS = 2500;
        public static boolean REVERSE_RIGHT_SERVO = true;     // Reverse right gate servo relative to left servo

        // =====================================================================
        // 1B. FLOWER SERVO (THREE DRIVER-SELECTABLE PRESETS)
        // =====================================================================
        public static boolean FLOWER_ENABLED = true;          // Master enable for the separate Flower servo
        public static int FLOWER_START_PRESET = 1;            // Preset commanded at initialization: 1, 2, or 3

        // Servo positions are normalized values from 0.0 to 1.0. These are starting examples;
        // calibrate against the actual linkage and keep the servo away from mechanical end stops.
        public static double FLOWER_POSITION_1 = 0.35;        // D-pad UP
        public static double FLOWER_POSITION_2 = 0.0;         // D-pad DOWN (low position)
        public static double FLOWER_POSITION_3 = 0.10;        // Circle / B (only if intake agitate is disabled)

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

        // ---------- Flower agitate (hold D-pad Right while at Position 2) ----------
        public static boolean FLOWER_AGITATE_ENABLED = true;   // Master on/off for flower agitate
        public static double FLOWER_AGITATE_DEG = 10.0;        // How far above the low position it moves
        public static double FLOWER_SERVO_RANGE_DEG = 300.0;   // Full travel of the flower servo
        public static long FLOWER_AGITATE_INTERVAL_MS = 150;   // Time up, then the same time down

        // =====================================================================
        // 2. INTAKE SUBSYSTEM
        // =====================================================================
        public static boolean REVERSE_INTAKE = false;         // Reverse intake motor spinning direction
        public static double INTAKE_IN_POWER = 0.7;           // Motor power when pulling items IN (Left Trigger)
        public static double INTAKE_OUT_POWER = 0.9;          // Motor power when ejecting items OUT (Left Bumper)
        public static double TRIGGER_THRESHOLD = 0.1;         // Trigger threshold to activate intake / shooter

        // ---------- Intake agitate (hold Circle / B) ----------
        public static boolean INTAKE_AGITATE_ENABLED = true;   // Master on/off for intake agitate
        public static int INTAKE_AGITATE_OUT_TICKS = 36;       // Quarter turn of a 1150 RPM motor (145.1 ticks/rev)
        public static double INTAKE_AGITATE_OUT_POWER = 0.5;   // Power for the short OUT move
        public static long INTAKE_AGITATE_OUT_TIMEOUT_MS = 150; // Ends the OUT move if ticks are not reached

        // =====================================================================
        // 2B. POSITION + HEADING HOLD (PINPOINT ODOMETRY) - TUNE THESE FIRST
        // =====================================================================
        // With all drive sticks neutral the robot brakes, waits until it has stopped, then latches its
        // Pinpoint X/Y/heading as the target and drives back to it whenever it is pushed.
        // Any drive-stick input releases the hold instantly. Tune HEADING first, then POSITION.

        // ---------- Master switches ----------
        public static boolean HOLD_ENABLED = false;               // Master on/off for the whole hold
        public static boolean HOLD_POSITION_ENABLED = true;      // Hold X/Y position
        public static boolean HOLD_HEADING_ENABLED = true;       // Hold heading so a push cannot spin the robot

        // ---------- Latching the target after the driver lets go ----------
        public static double HOLD_SETTLE_SPEED_IPS = 2.0;        // "Stopped" = slower than this (in/s)...
        public static double HOLD_SETTLE_TURN_DPS = 10.0;        // ...and turning slower than this (deg/s)...
        public static long HOLD_SETTLE_STILL_MS = 80;            // ...continuously for this long
        public static long HOLD_SETTLE_TIMEOUT_MS = 600;         // Latch anyway after this long, even if still moving

        // ---------- Position controller (field-frame PD, vector-limited) ----------
        public static double HOLD_AGGRESSION = 1.0;              // Multiplies position KP and KD together
        public static double HOLD_POSITION_KP = 0.12;            // Power per inch of position error
        public static double HOLD_VELOCITY_KD = 0.015;           // Power per inch/sec of speed (damping)
        public static double HOLD_MAX_POWER = 0.60;              // Cap on the total correction power
        public static double HOLD_MIN_POWER = 0.08;              // Push floor while outside tolerance (overcomes friction)
        public static double HOLD_STRAFE_MULTIPLIER = 1.1;       // Mecanum strafes less efficiently than it drives forward
        public static double HOLD_POSITION_TOLERANCE_IN = 0.4;   // No correction inside this radius (when also slow)
        public static double HOLD_VELOCITY_TOLERANCE_IPS = 1.0;  // "Slow" threshold used with the position tolerance
        public static double HOLD_VELOCITY_FILTER_ALPHA = 0.35;  // Low-pass on pose-derived velocity (0-1, higher = faster)

        // ---------- Heading controller (PD) ----------
        public static double HOLD_HEADING_KP = 0.020;            // Turn power per degree of heading error
        public static double HOLD_HEADING_KD = 0.0025;           // Turn power per deg/sec of turn rate (damping)
        public static double HOLD_HEADING_MAX_TURN = 0.50;       // Cap on turn power
        public static double HOLD_HEADING_MIN_TURN = 0.06;       // Turn floor while outside tolerance (overcomes friction)
        public static double HOLD_HEADING_TOLERANCE_DEG = 1.0;   // No correction inside this error

        // ---------- Direction fixes (test with the robot on blocks - see the tuning guide) ----------
        public static boolean HOLD_REVERSE_FORWARD = false;      // Flip if the hold pushes the robot AWAY along its forward axis
        public static boolean HOLD_REVERSE_STRAFE = false;       // Flip if the hold pushes the robot AWAY sideways
        public static boolean HOLD_HEADING_REVERSE = false;      // Flip if the hold turns the robot AWAY from its target heading

        // ---------- Safety ----------
        public static double HOLD_GIVE_UP_DISTANCE_IN = 24.0;    // Pushed farther than this: stop fighting, hold the new spot. 0 = never

        // ---------- Debug ----------
        public static boolean HOLD_DEBUG_TELEMETRY = true;       // Show hold error/speed/heading numbers (graphable in Dashboard)

        // =====================================================================
        // 3. LIMELIGHT / APRILTAG DISTANCE + YAW ALIGNMENT
        // =====================================================================
        public static int APRILTAG_PIPELINE = 0;                 // Limelight pipeline index
        public static long LIMELIGHT_MAX_RESULT_AGE_MS = 500;    // Reject stale camera results
        public static double LIMELIGHT_YAW_OFFSET_DEG = 0.0;     // Correct camera-to-robot yaw mounting offset (subtracted from tx)

        public static boolean ENABLE_APRILTAG_AUTO_ALIGN = false; // Disabled for now. true = A toggles yaw alignment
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
        public static double PINPOINT_X_POD_OFFSET_IN = -0.8373453485684133; // Pedro Pathing tuner value, inches; left is positive -1.0028966
        public static double PINPOINT_Y_POD_OFFSET_IN = 137.908676027313;  // Pedro  Pathing tuner value, inches; forward is positive
        public static boolean REVERSE_X_ENCODER = true;       // Reverse X pod encoder counting direction
        public static boolean REVERSE_Y_ENCODER = true;       // Reverse Y pod encoder counting direction
        // Off 0.0 | Red 0.285 | Orange 0.333 | Yellow 0.388 | Sage 0.444 | Green 0.500 | Azure 0.555 | Blue 0.611 | Indigo 0.666 | Violet 0.722 | White 1.0
        public static double RGB_LIGHT_POSITION = 0.555;       // Preset servo position for electric blue indicator color (#4BB4CB)
        public static long ALLIANCE_SHOW_DURATION_MS = 2000;   // Hold duration in ms to display selected alliance color (Red/Blue) when changed in init

        // =====================================================================
        // 6B. STATUS LIGHT TIMING (milliseconds)
        // =====================================================================
        // OFF = 0 means solid on. ON = 0 (with OFF above 0) means dark.
        public static long INIT_ON_MS = 1000;                  // Idle blink during INIT
        public static long INIT_OFF_MS = 250;
        public static long TELEOP_ON_MS = 750;                // Idle blink during TeleOp
        public static long TELEOP_OFF_MS = 250;
        public static long READY_ON_MS = 500;                  // Quick green "up to speed" blink
        public static long READY_OFF_MS = 200;
        public static double SHOOTER_READY_TOLERANCE_TPS = 50.0; // "Up to speed" = within this of the target velocity

        // ---------- End-of-match park warning (disabled for now) ----------
        public static boolean PARK_WARNING_ENABLED = false;
        public static double END_GAME_PARK_WARNING_SEC = 5.0;  // Seconds before end of match (120s total)
        public static long PARK_ON_MS = 70;                    // Each flash is the next color
        public static long PARK_OFF_MS = 0;

        // =====================================================================
        // 7. HARDWARE CONFIGURATION NAMES (ROBOT CONFIG)
        // =====================================================================
        // ---------- Drivetrain Motors ----------
        public static String FRONT_LEFT_NAME = "front_left";   // Hardware configuration name for Front Left drive motor
        // Preserve the original project's right-side mapping: the Robot Configuration names
        // for the physical right-side motors are intentionally crossed in this robot's setup.
        public static String FRONT_RIGHT_NAME = "back_right";  // Hardware configuration name mapped to physical Front Right
        public static String BACK_LEFT_NAME = "back_left";     // Hardware configuration name for Back Left drive motor
        public static String BACK_RIGHT_NAME = "front_right";  // Hardware configuration name mapped to physical Back Right

        // ---------- Subsystem Motors & Servos ----------
        public static String INTAKE_NAME = "intake";           // Hardware configuration name for Intake motor
        public static String SHOOTER_NAME = "shooter";         // Hardware configuration name for Shooter motor
        public static String GATE_LEFT_NAME = "GateLeft";      // Hardware configuration name for Left Gate servo
        public static String GATE_RIGHT_NAME = "GateRight";    // Hardware configuration name for Right Gate servo
        public static String FLOWER_SERVO_NAME = "flower";    // Hardware configuration name for Flower servo
        public static String SERVO_NAME = "servo";             // Legacy fallback hardware configuration name

        // ---------- Sensors & Indicators ----------
        public static String PINPOINT_NAME = "pinpoint";       // Hardware configuration name for goBILDA Pinpoint Odometry Computer
        public static String LIMELIGHT_NAME = "limelight";     // Hardware configuration name for Limelight 3A vision sensor
        public static String RGB_LIGHT_NAME = "rgb_light";     // Hardware configuration name for goBILDA RGB Indicator Light (Servo)
    }

    // ---------- Hardware Devices ----------

    private void updateAutoGate(long now) {
        boolean r2 = gamepad1.right_trigger > Config.TRIGGER_THRESHOLD;
        if (!r2) {
            if (autoGateFired) {          // R2 released: lower the gate
                servoStatePos1 = true;
                servoTimerActive = false;
                servoPos2StartMs = 0;
                autoGateFired = false;
            }
            return;
        }
        if (Config.AUTO_GATE_ENABLED && !autoGateFired
                && servoStatePos1 && isShooterUpToSpeed()) {
            servoStatePos1 = false;       // raise gate
            servoTimerActive = false;     // no 2.5 s timer, stays up while R2 is held
            autoGateFired = true;
        }
    }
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

    // ---------- Motor & Actuator Caching for Bus & Power Efficiency ----------
    private double lastGateLeftPos = -999;
    private double lastGateRightPos = -999;
    private double lastIntakePower = -999;

    // ---------- Intake agitate state ----------
    private long intakeAgitateStartMs = 0L; // 0 = not agitating
    private int intakeAgitateStartTicks = 0;
    private boolean intakeAgitateOutDone = false;

    private boolean shooterRumbling = false;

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
    private boolean flowerAgitating = false;
    private long flowerAgitateStartMs = 0L;

    // ---------- Tuneable Shooter Ramping & Distance State ----------
    private long shooterRampStartMs = 0;
    private double currentShooterVelocity = 0.0;
    private double shooterGoalVelocity = 0.0; // Full target before ramping, used for "up to speed"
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
    private enum DriveOwner { DRIVER, WHEEL_TEST, APRILTAG_ALIGN, HOLD_SETTLE, POSITION_HOLD, STOPPED }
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

        static DriveCommand holdSettle() {
            // Zero motor command (BRAKE) while the hold waits for the robot to stop.
            return new DriveCommand(DriveOwner.HOLD_SETTLE, 0.0, 0.0, 0.0);
        }
    }

    private double lastAppliedFL = 0.0;
    private double lastAppliedFR = 0.0;
    private double lastAppliedBL = 0.0;
    private double lastAppliedBR = 0.0;

    // ---------- OpMode State Variables ----------

    private boolean autoGateFired = false;
    private boolean autoAlignActive = false;
    private boolean previousA = false, previousB = false, previousY = false, previousX = false;
    private boolean previousOptions = false, previousInitX = false, previousDpadLeft = false;
    private boolean previousDpadUp = false, previousDpadDown = false;

    private double fieldHeadingOffsetDeg = 0.0;

    // ---------- Position / heading hold state ----------
    // OFF      : hold not engaged (driver or an assist owns the drivetrain)
    // SETTLING : sticks are neutral; brake until the robot has stopped, then latch the target
    // HOLDING  : target latched; PD correction active
    private enum HoldPhase { OFF, SETTLING, HOLDING }
    private HoldPhase holdPhase = HoldPhase.OFF;
    private long holdSettleStartNs = 0L;
    private long holdStillSinceNs = 0L; // 0 = not currently still
    private int holdGiveUpCount = 0;    // Times the hold gave up after being pushed past HOLD_GIVE_UP_DISTANCE_IN
    private String holdStatus = "ARMED - WAITING FOR NEUTRAL STICKS";

    // Pose-derived motion estimate (Pinpoint field frame). Runs every loop, whatever the hold is doing.
    private long holdLastPoseNs = 0L;
    private double holdLastXIn = 0.0, holdLastYIn = 0.0, holdLastHeadingDeg = 0.0;
    private double holdVelXIps = 0.0, holdVelYIps = 0.0, holdHeadingRateDps = 0.0;

    // Latched target, live error (target - current) and the last correction that was commanded.
    private double holdTargetXIn = 0.0, holdTargetYIn = 0.0, holdTargetHeadingDeg = 0.0;
    private double holdErrXIn = 0.0, holdErrYIn = 0.0, holdErrHeadingDeg = 0.0;
    private double holdCmdForward = 0.0, holdCmdStrafeRight = 0.0, holdCmdTurn = 0.0;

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
            updateCustomServo(now);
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
                updateHoldMotionEstimate();
            }

            handleButtons(now);

            runIntake();

            // Read the closest outer tag of the locked alliance before calculating shooter velocity.
            TagView tagView = readAprilTags();
            runShooter(now, tagView);

            updateAutoGate(now);

            updateShooterRumble();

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

        gamepad1.stopRumble();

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
    private static final double COLOR_RED_POS = 0.285; // 0.277 sits on the off/red edge and can show as off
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

    /** True during the "on" part of an on/off blink cycle. */
    private static boolean isBlinkOn(long now, long onMs, long offMs) {
        if (offMs <= 0) return true;
        if (onMs <= 0) return false;
        return now % (onMs + offMs) < onMs;
    }

    private void updateShooterRumble() {
        boolean ready = isShooterUpToSpeed();
        if (ready && !shooterRumbling) {
            gamepad1.rumble(1.0, 1.0, Gamepad.RUMBLE_DURATION_CONTINUOUS);
            shooterRumbling = true;
        } else if (!ready && shooterRumbling) {
            gamepad1.stopRumble();
            shooterRumbling = false;
        }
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

    /** True while R2 is held and the shooter is within tolerance of its target velocity. */
    private boolean isShooterUpToSpeed() {
        if (shooter == null || shooterGoalVelocity <= 0.0) return false;
        return Math.abs(shooter.getVelocity() - shooterGoalVelocity) <= Config.SHOOTER_READY_TOLERANCE_TPS;
    }

    /** True while the feeder gate is commanded up (position 2). */
    private boolean isGateUp() {
        return Config.SERVO_ENABLED && (gateLeft != null || gateRight != null) && !servoStatePos1;
    }

    /** INIT: show alliance color after a change, otherwise idle blink. */
    private void updateInitIndicatorLight(long now) {
        if (rgbLight == null) return;

        if (now - allianceShowStartMs < Config.ALLIANCE_SHOW_DURATION_MS) {
            setIndicatorLightPosition(Config.RED_ALLIANCE ? COLOR_RED_POS : COLOR_BLUE_POS);
        } else {
            blinkLight(now, idleColor(), Config.INIT_ON_MS, Config.INIT_OFF_MS);
        }
    }

    /** TeleOp priority: park warning, auto-align, gate up, up to speed, idle. */
    private void updateTeleOpIndicatorLight(long now, double matchTimeRemainingSec, TagView tagView) {
        if (rgbLight == null) return;

        // 1. End-of-match park warning (off unless PARK_WARNING_ENABLED)
        if (Config.PARK_WARNING_ENABLED && matchTimeRemainingSec <= Config.END_GAME_PARK_WARNING_SEC
                && matchTimeRemainingSec >= -10.0) {
            long cycleMs = safeInterval(Config.PARK_ON_MS + Config.PARK_OFF_MS);
            int colorIndex = (int) ((now / cycleMs) % PARK_WARNING_COLORS.length);
            blinkLight(now, PARK_WARNING_COLORS[colorIndex], Config.PARK_ON_MS, Config.PARK_OFF_MS);
            return;
        }

        // 2. Auto-align: red -> green (only reachable if ENABLE_APRILTAG_AUTO_ALIGN is true)
        if (autoAlignActive) {
            double progress = 0.0;
            if (tagView != null && alignTagSeen) {
                double minErr = Config.ALIGN_YAW_TOLERANCE_DEG;
                double maxErr = Math.max(minErr + 0.1, Config.ALIGN_LIGHT_MAX_ERROR_DEG);
                progress = 1.0 - clip((Math.abs(tagView.yawErrorDeg) - minErr) / (maxErr - minErr), 0.0, 1.0);
            }
            setIndicatorLightPosition(COLOR_RED_POS + progress * (COLOR_GREEN_POS - COLOR_RED_POS));
            return;
        }

        // 3. Gate up: solid green
        if (isGateUp()) {
            setIndicatorLightPosition(COLOR_GREEN_POS);
            return;
        }

        // 4. Shooter up to speed: quick green blink
        if (isShooterUpToSpeed()) {
            blinkLight(now, COLOR_GREEN_POS, Config.READY_ON_MS, Config.READY_OFF_MS);
            return;
        }

        // 5. Idle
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
            if (Config.REVERSE_SERVO) {
                normPos = 1.0 - normPos;
            }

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
            intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // Encoder position is still readable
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
        if ((gateLeft == null && gateRight == null) || !Config.SERVO_ENABLED) return;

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

        double leftNormPos = normPos;
        double rightNormPos = Config.REVERSE_RIGHT_SERVO ? (1.0 - normPos) : normPos;

        // Caching: Only call hardware setPosition if position changed to save bus traffic & power
        if (gateLeft != null && Math.abs(leftNormPos - lastGateLeftPos) >= 0.0005) {
            gateLeft.setPosition(leftNormPos);
            lastGateLeftPos = leftNormPos;
        }
        if (gateRight != null && Math.abs(rightNormPos - lastGateRightPos) >= 0.0005) {
            gateRight.setPosition(rightNormPos);
            lastGateRightPos = rightNormPos;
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
        applyFlowerAgitate(now);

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

    /** While D-pad Right is held at the low preset, alternate between low and low + FLOWER_AGITATE_DEG. */
    private void applyFlowerAgitate(long now) {
        boolean requested = Config.FLOWER_AGITATE_ENABLED && opModeIsActive()
                && gamepad1.dpad_right && !gamepad1.right_bumper // R1 + D-pad is the wheel test
                && flowerPreset == 2;
        boolean atLow = Math.abs(flowerCurrentPosition - flowerTargetPosition)
                <= Math.max(0.001, Config.FLOWER_TARGET_TOLERANCE);

        if (!requested || (!flowerAgitating && !atLow)) {
            flowerAgitating = false; // Target stays at the preset, so the servo returns to low
            return;
        }
        if (!flowerAgitating) {
            flowerAgitating = true;
            flowerAgitateStartMs = now;
        }

        long step = (now - flowerAgitateStartMs) / safeInterval(Config.FLOWER_AGITATE_INTERVAL_MS);
        if (step % 2 == 0) {
            double offset = Math.max(0.0, Config.FLOWER_AGITATE_DEG)
                    / Math.max(1.0, Config.FLOWER_SERVO_RANGE_DEG);
            if (Config.FLOWER_REVERSE) offset = -offset;
            flowerTargetPosition = clip(flowerTargetPosition + offset,
                    Config.FLOWER_MIN_POSITION, Config.FLOWER_MAX_POSITION);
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
                resetPositionHold();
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

        // Flower presets: D-pad Up/Down = Positions 1/2.
        // B = Position 3 only when intake agitate is disabled (otherwise B belongs to the intake).
        // R1 + D-pad remains reserved for the single-wheel test and suppresses Flower commands.
        if (pressedB && !Config.INTAKE_AGITATE_ENABLED) {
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
        resetPositionHold();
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
            resetPositionHold();
            return runManualDrive(robotHeadingDeg);
        }

        if (autoAlignActive) {
            resetPositionHold();
            DriveCommand alignCommand = runAprilTagAlign(tagView, now);
            return autoAlignActive ? alignCommand : DriveCommand.stop();
        }

        if (Config.HOLD_ENABLED && pinpoint != null) {
            return runPositionHold();
        }

        resetPositionHold();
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
     * Pose-derived field-frame velocity and turn rate. Updated every loop, even while the driver is
     * driving, so the numbers are already valid the instant the sticks go neutral.
     */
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
            if (dtSec < 0.002) return; // Too soon for a meaningful difference; keep the older sample
            if (dtSec <= 0.25) {
                double alpha = clip(Config.HOLD_VELOCITY_FILTER_ALPHA, 0.01, 1.0);
                double rawVx = clip((x - holdLastXIn) / dtSec, -150.0, 150.0);
                double rawVy = clip((y - holdLastYIn) / dtSec, -150.0, 150.0);
                double rawRate = clip(normalizeDegrees(heading - holdLastHeadingDeg) / dtSec, -1000.0, 1000.0);
                holdVelXIps += alpha * (rawVx - holdVelXIps);
                holdVelYIps += alpha * (rawVy - holdVelYIps);
                holdHeadingRateDps += alpha * (rawRate - holdHeadingRateDps);
            } else {
                // Long scheduling gap: do not invent a velocity spike from it.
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

    /**
     * Position + heading hold. Called only by the drivetrain arbiter, and only when the driver has no
     * stick input and no assist (AprilTag align) owns the drivetrain.
     *
     *  SETTLING: command zero power (the motors are in BRAKE) until the robot has been still for
     *            HOLD_SETTLE_STILL_MS, then latch the current Pinpoint pose as the target. Latching
     *            AFTER the robot stops means it is never dragged back to where the sticks were released.
     *  HOLDING : position PD in the Pinpoint field frame, limited as a vector so the correction always
     *            points at the target, then rotated into robot forward / right. A separate PD holds heading.
     */
    private DriveCommand runPositionHold() {
        boolean holdPosition = Config.HOLD_POSITION_ENABLED;
        boolean holdHeading = Config.HOLD_HEADING_ENABLED;
        if (!Config.HOLD_ENABLED || pinpoint == null || !(holdPosition || holdHeading)) {
            resetPositionHold();
            return DriveCommand.stop();
        }

        // A faulted Pinpoint (pod missing, IMU runaway, bad read) must never be allowed to drive the robot.
        if (String.valueOf(pinpoint.getDeviceStatus()).startsWith("FAULT")) {
            resetPositionHold();
            holdStatus = "PINPOINT FAULT - HOLD OFF";
            return DriveCommand.stop();
        }

        double x = pinpoint.getPosX(DistanceUnit.INCH);
        double y = pinpoint.getPosY(DistanceUnit.INCH);
        // Raw Pinpoint heading: it shares a frame with the X/Y pose (REVERSE_HEADING only affects field-centric driving).
        double heading = pinpoint.getHeading(AngleUnit.DEGREES);
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) {
            resetPositionHold();
            holdStatus = "BAD POSE - HOLD OFF";
            return DriveCommand.stop();
        }

        long nowNs = System.nanoTime();

        if (holdPhase == HoldPhase.OFF) {
            holdPhase = HoldPhase.SETTLING;
            holdSettleStartNs = nowNs;
            holdStillSinceNs = 0L;
        }

        // ---------- SETTLING: brake, wait for the robot to stop, then latch ----------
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
                return DriveCommand.holdSettle();
            }

            holdTargetXIn = x;
            holdTargetYIn = y;
            holdTargetHeadingDeg = heading;
            holdPhase = HoldPhase.HOLDING;
        }

        // ---------- HOLDING ----------
        // Errors are target - current in the Pinpoint frame: X+ forward at heading 0, Y+ left, heading CCW+.
        holdErrXIn = holdTargetXIn - x;
        holdErrYIn = holdTargetYIn - y;
        holdErrHeadingDeg = normalizeDegrees(holdTargetHeadingDeg - heading);

        // Shoved a long way (or a pod lifted and tracking slipped): stop fighting and keep the new spot.
        double giveUpIn = Config.HOLD_GIVE_UP_DISTANCE_IN;
        if (holdPosition && giveUpIn > 0.0 && Math.hypot(holdErrXIn, holdErrYIn) > giveUpIn) {
            holdTargetXIn = x;
            holdTargetYIn = y;
            holdErrXIn = 0.0;
            holdErrYIn = 0.0;
            holdGiveUpCount++;
        }

        // ----- Position: field-frame PD, then rotate into robot forward / right -----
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

                // Proportional push toward the target, with a floor so it can overcome friction.
                double pushX = kp * holdErrXIn;
                double pushY = kp * holdErrYIn;
                double pushMag = Math.hypot(pushX, pushY);
                if (!inTolerance && pushMag > 1e-6 && pushMag < minPower) {
                    double floorScale = minPower / pushMag;
                    pushX *= floorScale;
                    pushY *= floorScale;
                }

                // Damping is applied AFTER the floor so it can still brake an approach.
                double outX = pushX - kd * holdVelXIps;
                double outY = pushY - kd * holdVelYIps;

                // Limit the total magnitude, not each axis, so the push always points at the target.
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

        // ----- Heading: PD in CCW-positive units -----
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

                // The shared mixer treats +turn as clockwise, so a counter-clockwise correction is negative.
                turnCmd = (Config.HOLD_HEADING_REVERSE ? 1.0 : -1.0) * ccwTurn;
            }
        }

        if (!Double.isFinite(forwardCmd) || !Double.isFinite(strafeCmd) || !Double.isFinite(turnCmd)) {
            resetPositionHold();
            holdStatus = "BAD HOLD OUTPUT - HOLD OFF";
            return DriveCommand.stop();
        }

        holdCmdForward = forwardCmd;
        holdCmdStrafeRight = strafeCmd;
        holdCmdTurn = turnCmd;
        holdStatus = "HOLDING";
        return new DriveCommand(DriveOwner.POSITION_HOLD, forwardCmd, strafeCmd, turnCmd);
    }

    /** Releases the hold. The next neutral-stick period settles, then latches a fresh target. */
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

    /** The only drivetrain output point called during the active main loop. */
    private void applyDriveCommand(DriveCommand command) {
        // Last-line safety gate: even if a future caller selects the wrong mode, live driver
        // input replaces an automatic command before any motor receives power.
        if (hasManualDriveCommand()) {
            resetPositionHold();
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

    /**
     * Intake priority: L1 (out), then B agitate, then L2 (in).
     * Agitate spins OUT for about a quarter turn once, then IN for as long as B stays held.
     */
    private void runIntake() {
        if (intake == null) return;
        long now = System.currentTimeMillis();
        boolean agitate = Config.INTAKE_AGITATE_ENABLED && gamepad1.b && !gamepad1.left_bumper;
        if (!agitate) intakeAgitateStartMs = 0L; // The next press starts a fresh cycle

        double targetPower = 0.0;
        if (gamepad1.left_bumper) {
            targetPower = -Config.INTAKE_OUT_POWER;
        } else if (agitate) {
            if (intakeAgitateStartMs == 0L) {
                intakeAgitateStartMs = now;
                intakeAgitateStartTicks = intake.getCurrentPosition();
                intakeAgitateOutDone = false;
            }
            if (!intakeAgitateOutDone) {
                intakeAgitateOutDone =
                        intakeAgitateStartTicks - intake.getCurrentPosition() >= Config.INTAKE_AGITATE_OUT_TICKS // OUT counts down
                                || now - intakeAgitateStartMs >= Config.INTAKE_AGITATE_OUT_TIMEOUT_MS;
            }
            targetPower = intakeAgitateOutDone ? Config.INTAKE_IN_POWER : -Config.INTAKE_AGITATE_OUT_POWER;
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
        telemetry.addLine("[L2] Intake IN | [L1] Intake OUT | [R2] Shooter (interpolated distance velocity)");
        telemetry.addLine("[Square/X] Toggle Alliance (Init) / Feeder Servo (TeleOp)");
        telemetry.addLine("[Cross/A] Yaw-align (disabled in Config)");
        telemetry.addLine(Config.INTAKE_AGITATE_ENABLED
                ? "[Circle/B hold] Intake agitate"
                : "[Circle/B] Flower Position 3");
        telemetry.addLine("[D-pad Up/Down] Flower Positions 1/2 | [D-pad Right hold] Flower agitate at Position 2");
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
        String holdLine = !Config.HOLD_ENABLED ? "DISABLED (CONFIG)"
                : (pinpoint == null ? "UNAVAILABLE (NO PINPOINT)"
                : (autoAlignActive ? "BYPASSED (APRILTAG ALIGN)"
                : (hasManualDriveCommand() ? "SUSPENDED (DRIVER INPUT)"
                : holdStatus)));
        telemetry.addData("Position Hold", holdLine);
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
                // Plain numbers so FTC Dashboard can graph them
                telemetry.addData("hold_err_in", Math.hypot(holdErrXIn, holdErrYIn));
                telemetry.addData("hold_speed_ips", Math.hypot(holdVelXIps, holdVelYIps));
                telemetry.addData("hold_heading_err_deg", holdErrHeadingDeg);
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
        telemetry.addData("Shooter Up To Speed", isShooterUpToSpeed() ? "YES" : "NO");
        telemetry.addData("Shooter Distance Mode", Config.SHOOTER_DISTANCE_CONTROL_ENABLED
                ? "INTERPOLATED / CLAMPED" : String.format(Locale.US, "FIXED %.0f t/s", Config.SHOOTER_MANUAL_VELOCITY));
        telemetry.addData("Feeder Gates", (gateLeft != null || gateRight != null)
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
        telemetry.addData("Agitating", "Intake %s | Flower %s",
                intakeAgitateStartMs != 0L ? "YES" : "NO",
                flowerAgitating ? "YES" : "NO");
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