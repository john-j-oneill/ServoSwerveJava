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
import org.opencv.core.Rect;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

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
 *   <li>A: start hunting. B: stop (back to dance mat driving)</li>
 *   <li>Hold right trigger: take over with the sticks, in any mode</li>
 *   <li>X: reset the "towers smashed" counter. Y: reset the heading</li>
 * </ul>
 * While not hunting, the dance mat on gamepad 1 drives, as in Dance Swerve.
 *
 * <p>How it hunts: spin on the spot until a tower is in view, turn to face
 * it and drive up to it, charge blind for a moment to knock it over, back
 * up, and look for the next one. After a full turn with nothing in sight,
 * it celebrates. Which colours count, and every speed and threshold, can be
 * changed live from FTC Dashboard's "Swerve Tower Hunter" group, and the
 * Dashboard shows the camera with what it's detecting.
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
    public static boolean HUNT_RED = true;
    public static boolean HUNT_BLUE = true;
    public static boolean HUNT_YELLOW = true;
    /** Off by default: Into The Deep samples come in red, blue and yellow only. */
    public static boolean HUNT_GREEN = false;
    /** Blobs smaller than this (pixels) are ignored as noise. */
    public static double MIN_BLOB_AREA = 60;
    /** Blobs closer than this (pixels) count as touching, so join one group. */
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

    // ---- Behaviour -----------------------------------------------------------
    public static double SEARCH_TURN = 0.12;
    /** Seen for this long before chasing it, so a flicker doesn't count. */
    public static double CONFIRM_SECONDS = 0.15;
    /** Turned this far without seeing a tower: they're all down. */
    public static double GIVE_UP_DEG = 400;
    public static double APPROACH_SPEED = 0.2;
    public static double AIM_KP = 0.01;
    public static double AIM_TURN_LIMIT = 0.15;
    /** Only drive toward the tower when it's within this many degrees of straight ahead. */
    public static double AIM_TOLERANCE_DEG = 8;
    /** Charge once the tower's base is this far down the image (1 = bottom edge). */
    public static double CLOSE_BOTTOM_FRACTION = 0.9;
    /** Lost sight of it after getting this close: it's just below the camera, so charge anyway. */
    public static double LOST_BUT_CLOSE_FRACTION = 0.7;
    public static double LOST_SECONDS = 0.6;
    public static double CHARGE_SPEED = 0.35;
    public static double CHARGE_SECONDS = 1.0;
    public static double BACKUP_SPEED = 0.25;
    public static double BACKUP_SECONDS = 0.8;
    public static double CELEBRATE_SECONDS = 3;
    /** Speed for the dance mat while not hunting. */
    public static double MAT_SPEED = 0.15;

    private enum State { WAITING, SEARCH, APPROACH, CHARGE, BACKUP, CELEBRATE }

    private SwerveDrive swerve;
    private State state = State.WAITING;
    private final ElapsedTime stateClock = new ElapsedTime();
    private int smashed = 0;

    @Override
    public void runOpMode() {
        telemetry = Dashboard.wrap(telemetry);
        swerve = new SwerveDrive(hardwareMap);
        DashboardMap map = new DashboardMap(swerve);
        IMU imu = SwerveDrive.initImu(hardwareMap);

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
        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(IMAGE_WIDTH, IMAGE_HEIGHT))
                .addProcessors(detectors)
                .build();
        Dashboard.streamCamera(portal);
        // Switch off the colours turned off in the settings (green by default)
        // straight away; the loop below keeps following the settings.
        boolean[] detectorOn = {HUNT_RED, HUNT_BLUE, HUNT_YELLOW, HUNT_GREEN};
        for (int i = 0; i < detectors.length; i++) {
            portal.setProcessorEnabled(detectors[i], detectorOn[i]);
        }

        telemetry.addLine("TOWER HUNTER");
        telemetry.addLine();
        telemetry.addLine("Build some stripy towers (at least 3 blocks, neighbours in different "
                + "colours), press START, then A on gamepad 2 to hunt. "
                + "The dance mat drives until then.");
        telemetry.addLine();
        telemetry.addLine("The camera view is on FTC Dashboard.");
        telemetry.update();
        waitForStart();
        imu.resetYaw();
        swerve.resetOdometry(0);

        double lastHeading = 0;
        double turnedDeg = 0;
        double seenSince = -1;
        double lastSeen = -1;
        TowerFinder.Box lastTarget = null;
        double chargeHeading = 0;
        ElapsedTime clock = new ElapsedTime();

        while (opModeIsActive()) {
            double now = clock.seconds();
            double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            swerve.updateOdometry(headingDeg);

            // Team member's buttons.
            if (gamepad2.aWasPressed()) {
                enter(State.SEARCH);
                turnedDeg = 0;
                seenSince = -1;
            }
            if (gamepad2.bWasPressed()) {
                enter(State.WAITING);
            }
            if (gamepad2.xWasPressed()) {
                smashed = 0;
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
                }
            }

            // Find the towers in the latest camera frame.
            List<TowerFinder.Box> blobs = new ArrayList<>();
            for (int i = 0; i < detectors.length; i++) {
                if (!detectorOn[i]) continue;
                for (ColorBlobLocatorProcessor.Blob blob : detectors[i].getBlobs()) {
                    if (blob.getContourArea() < MIN_BLOB_AREA) continue;
                    Rect r = blob.getBoxFit().boundingRect();
                    blobs.add(TowerFinder.Box.ofColour(r.x, r.y, r.width, r.height, i));
                }
            }
            List<TowerFinder.Box> towers = TowerFinder.towers(
                    TowerFinder.group(blobs, GROUP_GAP_PX), MIN_TOWER_HEIGHT_PX, MIN_TALLNESS,
                    MIN_BANDS);
            TowerFinder.Box target = TowerFinder.closest(towers);
            if (target != null) {
                if (seenSince < 0) seenSince = now;
                lastSeen = now;
                lastTarget = target;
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
                    case SEARCH:
                        turnedDeg += Math.abs(HeadingController.wrapDegrees(headingDeg - lastHeading));
                        command = new DriveCommand(0, 0, SEARCH_TURN);
                        if (target != null && now - seenSince >= CONFIRM_SECONDS) {
                            enter(State.APPROACH);
                        } else if (turnedDeg >= GIVE_UP_DEG) {
                            enter(State.CELEBRATE);
                        }
                        break;

                    case APPROACH:
                        if (target == null) {
                            command = DriveCommand.STOP;
                            if (lastSeen < 0 || now - lastSeen > LOST_SECONDS) {
                                if (lastTarget != null
                                        && lastTarget.bottom() >= LOST_BUT_CLOSE_FRACTION * IMAGE_HEIGHT) {
                                    chargeHeading = headingDeg;
                                    enter(State.CHARGE);
                                } else {
                                    turnedDeg = 0;
                                    enter(State.SEARCH);
                                }
                            }
                        } else {
                            double omega = HeadingController.turnSpeed(headingDeg + bearing, headingDeg,
                                    AIM_KP, AIM_TURN_LIMIT);
                            boolean aimed = Math.abs(bearing) <= AIM_TOLERANCE_DEG;
                            command = new DriveCommand(0, aimed ? APPROACH_SPEED : 0, omega);
                            if (aimed && target.bottom() >= CLOSE_BOTTOM_FRACTION * IMAGE_HEIGHT) {
                                chargeHeading = headingDeg + bearing;
                                enter(State.CHARGE);
                            }
                        }
                        break;

                    case CHARGE:
                        command = new DriveCommand(0, CHARGE_SPEED,
                                HeadingController.turnSpeed(chargeHeading, headingDeg, AIM_KP, AIM_TURN_LIMIT));
                        if (stateClock.seconds() >= CHARGE_SECONDS) {
                            smashed++;
                            enter(State.BACKUP);
                        }
                        break;

                    case BACKUP:
                        command = new DriveCommand(0, -BACKUP_SPEED,
                                HeadingController.turnSpeed(chargeHeading, headingDeg, AIM_KP, AIM_TURN_LIMIT));
                        if (stateClock.seconds() >= BACKUP_SECONDS) {
                            turnedDeg = 0;
                            seenSince = -1;
                            lastTarget = null;
                            enter(State.SEARCH);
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
            lastHeading = headingDeg;

            telemetry.addLine(headline());
            telemetry.addLine(String.format(Locale.US, "TOWERS SMASHED: %d", smashed));
            telemetry.addLine();
            telemetry.addData("Towers in view", towers.size());
            if (target != null) {
                telemetry.addData("Target", "%s, %.0f deg %s", target,
                        Math.abs(bearing), bearing >= 0 ? "left" : "right");
            }
            StringBuilder on = new StringBuilder();
            for (int i = 0; i < colourNames.length; i++) {
                if (detectorOn[i]) on.append(on.length() > 0 ? ", " : "").append(colourNames[i]);
            }
            telemetry.addData("Looking for", on.length() > 0 ? on.toString() : "(nothing)");
            telemetry.addData("Camera", "%.0f fps", portal.getFps());
            telemetry.addLine();
            telemetry.addLine("Gamepad 2: A hunt, B stop, hold RT to drive, X reset count");
            telemetry.update();
            map.update(headingDeg);
        }
        portal.close();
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
            case SEARCH: return "SEARCHING...";
            case APPROACH: return "TARGET SPOTTED!";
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
