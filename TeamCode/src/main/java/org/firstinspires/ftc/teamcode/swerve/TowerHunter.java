package org.firstinspires.ftc.teamcode.swerve;

import android.util.Size;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.Scalar;

import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Outreach game: kids build towers from Into The Deep samples (red, blue
 * and yellow blocks), and Swervo finds them with its webcam and knocks them
 * down. A tower needs at least three blocks with neighbours in different
 * colours, like red-blue-red (MIN_BANDS): "build a stripy tower and Swervo
 * will come for it".
 *
 * <p>Needs a USB webcam named {@code Webcam 1} in the robot configuration,
 * mounted low at the front of the robot, tilted slightly down.
 *
 * <p>Team member (gamepad 2):
 * <ul>
 *   <li>A: start hunting, with the robot in the middle of the pen. B: stop
 *       (back to dance mat driving)</li>
 *   <li>Hold right trigger: take over with the sticks, in any mode</li>
 *   <li>X: reset the "towers smashed" counter. Y: reset the heading</li>
 * </ul>
 * While not hunting, the dance mat on gamepad 1 drives, as in Dance Swerve.
 *
 * <p>How it hunts: it patrols slowly, crab-walking across the pen while its
 * googly eyes sweep left and right (swerve can drive one way while looking
 * another). Odometry keeps it inside the pen, so start it in the middle.
 * When it spots a tower it stops, turns until the tower is dead ahead,
 * pauses while the wheels swing forward, then charges at high speed, still
 * steering at the tower while it can see it. It carries on a few inches
 * past where the tower dropped out of view, backs up, and patrols again.
 * After a while with nothing in sight, it celebrates. Which colours count,
 * and every speed and threshold, can be changed live from FTC Dashboard's
 * "Swerve Tower Hunter" group, and the Dashboard shows the camera with what
 * it's detecting.
 */
@Config("Swerve Tower Hunter")
@TeleOp(name = "Tower Hunter", group = "Swerve")
public class TowerHunter extends LinearOpMode {

    // ---- Camera and detection ----------------------------------------------
    public static int IMAGE_WIDTH = 320;
    public static int IMAGE_HEIGHT = 240;
    /** The webcam's horizontal field of view; about 60 for a Logitech C920 at 4:3. */
    public static double CAMERA_HFOV_DEG = 60;
    /**
     * Ignore the image above this line, in the SDK's "unity" coordinates
     * (+1 is the top edge, -1 the bottom, 0 the middle). Keeps people beyond
     * the walls out of view. Applied at init.
     */
    public static double ROI_TOP = 0.4;
    /** At most this many labelled pictures a second to FTC Dashboard. Applied at init. */
    public static double STREAM_MAX_FPS = 10;
    public static boolean HUNT_RED = true;
    public static boolean HUNT_BLUE = true;
    public static boolean HUNT_YELLOW = true;
    /** Off by default: Into The Deep samples come in red, blue and yellow only. */
    public static boolean HUNT_GREEN = false;
    /** Blobs smaller than this (pixels) are ignored as noise. */
    public static double MIN_BLOB_AREA = 60;
    /** Blobs stacked closer than this (pixels, vertically) count as touching, so join one group. */
    public static double GROUP_GAP_PX = 6;
    /**
     * A tower must be at least this tall (pixels) and this many times taller
     * than wide. A sample lying flat is over twice as wide as tall, so three
     * flat samples stacked are only about 1.3 times taller than wide.
     */
    public static double MIN_TOWER_HEIGHT_PX = 25;
    public static double MIN_TALLNESS = 1.0;
    /**
     * A tower must have at least this many colour bands going up (red-blue-red
     * is 3). Touching blocks of one colour merge into one band, so this is
     * also the number of blocks the camera can be sure of. A red shirt over
     * blue jeans is 2. 1 accepts any tall group.
     */
    public static int MIN_BANDS = 3;

    // ---- Patrol --------------------------------------------------------------
    public static double PATROL_SPEED = 0.12;
    /** While patrolling, look this far either side of the direction of travel. */
    public static double SWEEP_DEG = 35;
    public static double SWEEP_PERIOD_SECONDS = 3;
    /**
     * How hard it turns to keep looking where it's going. Too low and, after
     * turning back at the edge of the pen, it crab-walks a long way looking
     * backward; too high and the patrol looks twitchy.
     */
    public static double LOOK_KP = 0.015;
    public static double LOOK_TURN_LIMIT = 0.25;
    /**
     * Stay within this distance of where the hunt started (the middle of the
     * pen): farther out, it heads back in at a random angle.
     */
    public static double PEN_RADIUS_IN = 24;
    /** How widely the new direction varies when it turns back in. */
    public static double BOUNCE_SPREAD_DEG = 60;
    /** Seen for this long before locking on, so a flicker doesn't count. */
    public static double CONFIRM_SECONDS = 0.15;
    /** Patrolled this long without spotting a tower: they're all down. */
    public static double GIVE_UP_SECONDS = 30;

    // ---- Lock on ---------------------------------------------------------------
    public static double ALIGN_KP = 0.012;
    public static double ALIGN_TURN_LIMIT = 0.25;
    /** Dead ahead means within this many degrees... */
    public static double ALIGN_TOLERANCE_DEG = 3;
    /** ...for this long. */
    public static double ALIGN_HOLD_SECONDS = 0.15;
    /** Lost sight of the tower for this long while locking on: back to patrolling. */
    public static double LOST_SECONDS = 0.6;
    /** The dramatic pause while the wheels swing to point forward. */
    public static double PRIME_SECONDS = 0.35;

    // ---- Charge ----------------------------------------------------------------
    public static double CHARGE_SPEED = 0.6;
    /** Keeps steering at the tower during the charge while it can see it. */
    public static double CHARGE_TRACK_KP = 0.01;
    /** The tower counts as reached once its base is this far down the image (1 = bottom edge). */
    public static double CLOSE_BOTTOM_FRACTION = 0.9;
    /** Keep going this far after reaching the tower (or losing sight of it below the camera). */
    public static double FOLLOW_THROUGH_IN = 8;
    /** Safety limits on a charge: distance, time, and how far past the pen radius it may go. */
    public static double CHARGE_MAX_IN = 60;
    public static double CHARGE_MAX_SECONDS = 2.5;
    public static double WALL_MARGIN_IN = 6;
    public static double BACKUP_SPEED = 0.25;
    public static double BACKUP_SECONDS = 0.8;
    public static double CELEBRATE_SECONDS = 3;
    /** Speed for the dance mat while not hunting. */
    public static double MAT_SPEED = 0.15;

    private enum State { WAITING, PATROL, LOCK_ON, PRIME, CHARGE, BACKUP, CELEBRATE }

    private SwerveDrive swerve;
    private State state = State.WAITING;
    private final ElapsedTime stateClock = new ElapsedTime();
    private int smashed = 0;
    private int missed = 0;

    @Override
    public void runOpMode() {
        telemetry = Dashboard.wrap(telemetry);
        swerve = new SwerveDrive(hardwareMap);
        DashboardMap map = new DashboardMap(swerve);
        IMU imu = SwerveDrive.initImu(hardwareMap);
        Random random = new Random();

        ColorRange[] colours = {ColorRange.RED, ColorRange.BLUE, ColorRange.YELLOW, ColorRange.GREEN};
        String[] colourNames = {"red", "blue", "yellow", "green"};
        ColorBlobLocatorProcessor[] detectors = new ColorBlobLocatorProcessor[colours.length];
        for (int i = 0; i < colours.length; i++) {
            detectors[i] = new ColorBlobLocatorProcessor.Builder()
                    .setTargetColorRange(colours[i])
                    .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                    .setRoi(ImageRegion.asUnityCenterCoordinates(-1, ROI_TOP, 1, -1))
                    .setDrawContours(true)
                    .setBlurSize(5)
                    .build();
        }
        // Runs after the detectors: finds the towers and draws a labelled
        // picture of what it decided, which is what the Dashboard shows.
        TowerVision vision = new TowerVision(detectors, new Scalar[]{
                new Scalar(255, 60, 60, 255), new Scalar(60, 120, 255, 255),
                new Scalar(255, 220, 0, 255), new Scalar(0, 200, 0, 255)});
        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(IMAGE_WIDTH, IMAGE_HEIGHT))
                .addProcessors(detectors)
                .addProcessor(vision)
                .build();
        Dashboard.streamCamera(vision, STREAM_MAX_FPS);
        // Switch off the colours turned off in the settings (green by default)
        // straight away; the loop below keeps following the settings.
        boolean[] detectorOn = {HUNT_RED, HUNT_BLUE, HUNT_YELLOW, HUNT_GREEN};
        for (int i = 0; i < detectors.length; i++) {
            portal.setProcessorEnabled(detectors[i], detectorOn[i]);
        }
        vision.setEnabled(detectorOn);

        telemetry.addLine("TOWER HUNTER");
        telemetry.addLine();
        telemetry.addLine("Build some stripy towers (at least 3 blocks, neighbours in different "
                + "colours), press START, put Swervo in the middle of the pen and press A on "
                + "gamepad 2 to hunt. The dance mat drives until then.");
        telemetry.addLine();
        telemetry.addLine("The camera view is on FTC Dashboard.");
        telemetry.update();
        waitForStart();
        imu.resetYaw();
        swerve.resetOdometry(0);

        double travelDeg = 90;
        double seenSince = -1;
        double lastSeen = -1;
        double alignedSince = -1;
        double chargeHeading = 0;
        double chargeStartX = 0;
        double chargeStartY = 0;
        double chargeStartTime = 0;
        double reachedAt = -1;
        ElapsedTime clock = new ElapsedTime();
        double lastLoop = 0;
        double loopMs = 0;

        while (opModeIsActive()) {
            double now = clock.seconds();
            // Smoothed loop time, to see how busy the Control Hub is.
            loopMs = 0.9 * loopMs + 0.1 * (now - lastLoop) * 1000;
            lastLoop = now;
            double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            swerve.updateOdometry(headingDeg);
            double x = swerve.getX();
            double y = swerve.getY();

            // Team member's buttons.
            if (gamepad2.aWasPressed()) {
                // Here is the middle of the pen; set off the way the eyes face.
                swerve.resetOdometry(headingDeg);
                map.clearTrail();
                x = 0;
                y = 0;
                travelDeg = headingDeg + 90;
                seenSince = -1;
                enter(State.PATROL);
            }
            if (gamepad2.bWasPressed()) {
                enter(State.WAITING);
            }
            if (gamepad2.xWasPressed()) {
                smashed = 0;
                missed = 0;
            }
            if (gamepad2.y) {
                imu.resetYaw();
                swerve.resetOdometry(0);
                map.clearTrail();
            }

            // Which colours to look for, switchable live.
            boolean[] wanted = {HUNT_RED, HUNT_BLUE, HUNT_YELLOW, HUNT_GREEN};
            for (int i = 0; i < detectors.length; i++) {
                if (wanted[i] != detectorOn[i]) {
                    portal.setProcessorEnabled(detectors[i], wanted[i]);
                    detectorOn[i] = wanted[i];
                    vision.setEnabled(detectorOn);
                }
            }

            // The towers in the latest camera frame, as TowerVision found them.
            TowerVision.Result seen = vision.latest();
            List<TowerFinder.Box> towers = seen.towers;
            TowerFinder.Box target = seen.target;
            if (target != null) {
                if (seenSince < 0) seenSince = now;
                lastSeen = now;
            } else {
                seenSince = -1;
            }
            double bearing = target == null ? 0
                    : TowerFinder.bearingDeg(target, IMAGE_WIDTH, CAMERA_HFOV_DEG);

            DriveCommand command;
            if (gamepad2.right_trigger > 0.5) {
                command = new DriveCommand(gamepad2.left_stick_x * 0.3,
                        -gamepad2.left_stick_y * 0.3, -gamepad2.right_stick_x * 0.15);
            } else {
                switch (state) {
                    case PATROL: {
                        double spread = (random.nextDouble() - 0.5) * BOUNCE_SPREAD_DEG;
                        travelDeg = bounce(x, y, travelDeg, PEN_RADIUS_IN, spread);
                        command = patrolCommand(travelDeg, stateClock.seconds(), headingDeg, PATROL_SPEED);
                        if (target != null && now - seenSince >= CONFIRM_SECONDS) {
                            alignedSince = -1;
                            enter(State.LOCK_ON);
                        } else if (stateClock.seconds() >= GIVE_UP_SECONDS) {
                            enter(State.CELEBRATE);
                        }
                        break;
                    }

                    case LOCK_ON:
                        if (target == null) {
                            command = DriveCommand.STOP;
                            alignedSince = -1;
                            if (now - lastSeen > LOST_SECONDS) {
                                enter(State.PATROL);
                            }
                        } else {
                            command = new DriveCommand(0, 0, HeadingController.turnSpeed(
                                    headingDeg + bearing, headingDeg, ALIGN_KP, ALIGN_TURN_LIMIT));
                            if (Math.abs(bearing) <= ALIGN_TOLERANCE_DEG) {
                                if (alignedSince < 0) alignedSince = now;
                                if (now - alignedSince >= ALIGN_HOLD_SECONDS) {
                                    chargeHeading = headingDeg + bearing;
                                    enter(State.PRIME);
                                }
                            } else {
                                alignedSince = -1;
                            }
                        }
                        break;

                    case PRIME:
                        // Googly eyes on the target; swing the wheels forward, ready.
                        command = null;
                        for (int i = 0; i < swerve.moduleCount(); i++) {
                            swerve.module(i).steer(Math.PI / 2);
                            swerve.module(i).setRawPower(0);
                        }
                        if (stateClock.seconds() >= PRIME_SECONDS) {
                            chargeStartX = x;
                            chargeStartY = y;
                            chargeStartTime = now;
                            reachedAt = -1;
                            enter(State.CHARGE);
                        }
                        break;

                    case CHARGE: {
                        double travelled = Math.hypot(x - chargeStartX, y - chargeStartY);
                        if (target != null) {
                            chargeHeading = headingDeg + bearing;
                            if (reachedAt < 0 && target.bottom() >= CLOSE_BOTTOM_FRACTION * IMAGE_HEIGHT) {
                                reachedAt = travelled;
                            }
                        } else if (reachedAt < 0 && lastSeen > chargeStartTime) {
                            // It was in view during the charge and has dropped below the camera.
                            reachedAt = travelled;
                        }
                        command = new DriveCommand(0, CHARGE_SPEED, HeadingController.turnSpeed(
                                chargeHeading, headingDeg, CHARGE_TRACK_KP, ALIGN_TURN_LIMIT));
                        boolean followedThrough = reachedAt >= 0 && travelled >= reachedAt + FOLLOW_THROUGH_IN;
                        boolean limit = travelled >= CHARGE_MAX_IN
                                || stateClock.seconds() >= CHARGE_MAX_SECONDS
                                || Math.hypot(x, y) >= PEN_RADIUS_IN + WALL_MARGIN_IN;
                        if (followedThrough || limit) {
                            if (reachedAt >= 0) smashed++; else missed++;
                            enter(State.BACKUP);
                        }
                        break;
                    }

                    case BACKUP:
                        command = new DriveCommand(0, -BACKUP_SPEED, HeadingController.turnSpeed(
                                chargeHeading, headingDeg, ALIGN_KP, ALIGN_TURN_LIMIT));
                        if (stateClock.seconds() >= BACKUP_SECONDS) {
                            // Head off somewhere new, back toward the middle.
                            travelDeg = Math.toDegrees(Math.atan2(-y, -x))
                                    + (random.nextDouble() - 0.5) * BOUNCE_SPREAD_DEG;
                            seenSince = -1;
                            enter(State.PATROL);
                        }
                        break;

                    case CELEBRATE:
                        command = null;
                        wiggleWheels(stateClock.seconds());
                        if (stateClock.seconds() >= CELEBRATE_SECONDS) {
                            enter(State.WAITING);
                        }
                        break;

                    default: // WAITING: the dance mat drives.
                        command = DanceSwerveTeleOp.matCommand(gamepad1, MAT_SPEED, false, headingDeg);
                        break;
                }
            }
            if (command != null) {
                swerve.drive(command);
            }

            vision.setStatus(String.format(Locale.US, "%s  smashed %d", headline(), smashed));
            telemetry.addLine(headline());
            telemetry.addLine(String.format(Locale.US, "TOWERS SMASHED: %d   (missed %d)", smashed, missed));
            telemetry.addLine();
            telemetry.addData("Towers in view", towers.size());
            if (target != null) {
                telemetry.addData("Target", "%s, %.0f deg %s", target,
                        Math.abs(bearing), bearing >= 0 ? "left" : "right");
            }
            telemetry.addData("Position", "x %.0f, y %.0f in from the middle (radius %.0f)",
                    x, y, PEN_RADIUS_IN);
            StringBuilder on = new StringBuilder();
            for (int i = 0; i < colourNames.length; i++) {
                if (detectorOn[i]) on.append(on.length() > 0 ? ", " : "").append(colourNames[i]);
            }
            telemetry.addData("Looking for", on.length() > 0 ? on.toString() : "(nothing)");
            telemetry.addData("Camera", "%.0f fps   loop %.0f ms", portal.getFps(), loopMs);
            telemetry.addLine();
            telemetry.addLine("Gamepad 2: A hunt (from the middle), B stop, hold RT to drive, X reset count");
            telemetry.update();
            map.update(headingDeg);
        }
        portal.close();
    }

    /**
     * Patrolling: drive slowly in the direction {@code travelDeg} (degrees on
     * the field: 90 is the way the robot faced at the start) while the robot
     * turns its camera to look along that direction, sweeping left and right.
     */
    static DriveCommand patrolCommand(double travelDeg, double t, double headingDeg, double speed) {
        double travel = Math.toRadians(travelDeg);
        double[] robot = DriveCommand.rotate(speed * Math.cos(travel), speed * Math.sin(travel),
                -Math.toRadians(headingDeg));
        // The robot's front points at heading + 90, so to look along the
        // direction of travel its heading is travelDeg - 90.
        double lookDeg = travelDeg - 90
                + SWEEP_DEG * Math.sin(2 * Math.PI * t / SWEEP_PERIOD_SECONDS);
        double omega = HeadingController.turnSpeed(lookDeg, headingDeg, LOOK_KP, LOOK_TURN_LIMIT);
        return new DriveCommand(robot[0], robot[1], omega);
    }

    /**
     * Keeps the patrol inside the pen: once the robot is farther than
     * {@code radius} from the middle and still heading outward, turn back
     * toward the middle, {@code spreadDeg} off to one side.
     */
    static double bounce(double x, double y, double travelDeg, double radius, double spreadDeg) {
        if (Math.hypot(x, y) <= radius) {
            return travelDeg;
        }
        double travel = Math.toRadians(travelDeg);
        boolean outward = Math.cos(travel) * x + Math.sin(travel) * y > 0;
        if (!outward) {
            return travelDeg;
        }
        return Math.toDegrees(Math.atan2(-y, -x)) + spreadDeg;
    }

    private void enter(State next) {
        state = next;
        stateClock.reset();
        if (next == State.WAITING) {
            swerve.stop();
        }
    }

    private String headline() {
        switch (state) {
            case PATROL: return "PATROLLING...";
            case LOCK_ON: return "TARGET SPOTTED! LOCKING ON...";
            case PRIME: return "TARGET LOCKED";
            case CHARGE: return "CHARGE!!!";
            case BACKUP: return "Backing up";
            case CELEBRATE: return "ALL TOWERS DOWN! VICTORY!";
            default: return "Waiting (dance mat drives). Gamepad 2 A to hunt.";
        }
    }

    /** A victory wiggle: the wheels swing back and forth together, without driving. */
    private void wiggleWheels(double t) {
        double angle = Math.PI / 2 + ((int) (t / 0.3) % 2 == 0 ? 0.6 : -0.6);
        for (int i = 0; i < swerve.moduleCount(); i++) {
            swerve.module(i).steer(angle);
            swerve.module(i).setRawPower(0);
        }
    }
}
