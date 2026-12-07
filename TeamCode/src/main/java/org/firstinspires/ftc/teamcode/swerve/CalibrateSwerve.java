package org.firstinspires.ftc.teamcode.swerve;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.io.IOException;
import java.util.Locale;

/**
 * Walks through calibrating each module's steering, with instructions on the
 * Driver Station, and saves the result on the hub (see SwerveCalibration).
 * Works from either gamepad.
 *
 * <p>For each module:
 * <ol>
 *   <li>Line the wheel up straight ahead with the D-pad.</li>
 *   <li>Turn it half a turn and line it up again. The servo travel between
 *       the two gives the scale.</li>
 *   <li>Spin the wheel and say which way its top moves. That decides which of
 *       the two positions is "forward", and so the offset.</li>
 * </ol>
 * Then a test mode points all four wheels with the sticks, and a last step
 * measures encoder ticks per inch by driving a known distance on the field.
 */
@Config("Swerve Calibrate")
@TeleOp(name = "Calibrate Swerve", group = "Swerve")
public class CalibrateSwerve extends LinearOpMode {

    public static double FINE_STEP = 0.002;
    public static double COARSE_STEP = 0.02;
    public static double TEST_POWER = 0.15;
    public static double STICK_THRESHOLD = 0.3;
    /** Servo travel between steps 1 and 2 below which it can't have been half a turn. */
    private static final double MIN_HALF_TURN_TRAVEL = SwerveCalibration.MIN_SCALE / 2;
    /** An FTC field tile is nominally 24 inches. */
    public static double DEFAULT_DISTANCE_IN = 24;
    public static double DISTANCE_DRIVE_SPEED = 0.25;
    public static double DISTANCE_HEADING_KP = 0.01;
    /** Fewer encoder ticks than this means the robot can't have driven the distance. */
    public static double MIN_DISTANCE_TICKS = 50;

    private enum Step {
        MENU, POINT_FORWARD, TURN_HALF, CHECK_DIRECTION, RESULT, TEST,
        DISTANCE_SETUP, DISTANCE_DRIVE, DISTANCE_RESULT
    }

    private SwerveDrive swerve;
    private DashboardMap map;
    private IMU imu;
    private double distanceIn = DEFAULT_DISTANCE_IN;
    private final SwerveKinematics kinematics = new SwerveKinematics(SwerveDrive.MODULE_POSITIONS);
    private final ElapsedTime clock = new ElapsedTime();

    private Step step = Step.MENU;
    private int module = 0;
    private double servo;
    private double firstPosition;
    private double secondPosition;
    private String warning = null;
    private SwerveCalibration before;
    private String saveMessage = "";

    // Buttons pressed since the last loop, on either gamepad.
    private boolean a, b, x, y, lb, rb, xHeld;
    private boolean dpadUp, dpadDown, dpadLeft, dpadRight;

    // D-pad auto-repeat.
    private boolean dpadHeld = false;
    private double dpadHeldSince;
    private double dpadLastRepeat;

    @Override
    public void runOpMode() {
        telemetry = Dashboard.wrap(telemetry);
        swerve = new SwerveDrive(hardwareMap);
        map = new DashboardMap(swerve);
        imu = SwerveDrive.initImu(hardwareMap);

        telemetry.addLine("Swerve calibration");
        telemetry.addLine();
        telemetry.addLine("Put the robot on a box so all four wheels are off the ground: "
                + "the wheels will turn and spin.");
        telemetry.addLine();
        telemetry.addLine("Press START (play) to begin.");
        telemetry.addLine();
        telemetry.addData("Current calibration", swerve.getCalibration().source);
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            readButtons();
            switch (step) {
                case MENU: menu(); break;
                case POINT_FORWARD: pointForward(); break;
                case TURN_HALF: turnHalf(); break;
                case CHECK_DIRECTION: checkDirection(); break;
                case RESULT: result(); break;
                case TEST: test(); break;
                case DISTANCE_SETUP: distanceSetup(); break;
                case DISTANCE_DRIVE: distanceDrive(); break;
                case DISTANCE_RESULT: distanceResult(); break;
            }
            telemetry.update();
            map.update(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
        }
    }

    // ---- Steps -------------------------------------------------------------

    private void menu() {
        stopAllMotors();
        line("SWERVE CALIBRATION");
        line("Robot on a box, wheels off the ground.");
        line("The front of the robot is the way it drives when you push the stick up.");
        line("");
        SwerveCalibration c = swerve.getCalibration();
        for (int i = 0; i < swerve.moduleCount(); i++) {
            line(String.format(Locale.US, "%s %s", i == module ? ">>" : "  ", SwerveDrive.describe(i)));
            line(String.format(Locale.US, "      offset %.4f   scale %.4f", c.offsets[i], c.scales[i]));
        }
        line(String.format(Locale.US, "Drive encoder: %.2f ticks per inch (%.3f per mm)",
                c.ticksPerInch, c.ticksPerInch / 25.4));
        line("");
        line("Using: " + c.source);
        line("");
        line("LB / RB: choose a module");
        line("A: calibrate the chosen module");
        line("Y: test all wheels");
        line("X: measure driving distance (do the wheels first)");

        if (x) step = Step.DISTANCE_SETUP;
        if (lb) module = (module + swerve.moduleCount() - 1) % swerve.moduleCount();
        if (rb) module = (module + 1) % swerve.moduleCount();
        if (a) startModule(module);
        if (y) step = Step.TEST;
    }

    private void startModule(int m) {
        module = m;
        warning = null;
        // Start where the current calibration thinks "straight ahead" is,
        // picking the lower of the two positions so there's room to turn
        // half a turn upwards in step 2.
        SwerveCalibration c = swerve.getCalibration();
        double ahead = SteeringMath.turnsToServo(SteeringMath.headingToTurns(Math.PI / 2), c.offsets[m], c.scales[m]);
        double behind = SteeringMath.turnsToServo(SteeringMath.headingToTurns(-Math.PI / 2), c.offsets[m], c.scales[m]);
        double start = Math.min(ahead, behind);
        moveServo(start <= 1 ? start : 0.25);
        step = Step.POINT_FORWARD;
    }

    private void pointForward() {
        stopAllMotors();
        moveServo(servo + nudge());

        line("STEP 1 OF 3: " + SwerveDrive.describe(module));
        line("");
        line("Use the D-pad to turn this wheel until it points straight ahead, "
                + "so it would roll toward the front of the robot. "
                + "Sight along the side of the robot to line it up.");
        line("");
        line("It doesn't matter yet which way round the wheel is.");
        line("");
        line("D-pad left / right: small steps");
        line("D-pad up / down: big steps (hold to repeat)");
        line("");
        line("A: lined up, next step");
        line("B: back to the menu");
        line("");
        line(String.format(Locale.US, "Servo position: %.3f", servo));
        if (servo <= 0 || servo >= 1) {
            line("The servo is at the end of its range.");
        }

        if (a) {
            firstPosition = servo;
            warning = null;
            // Jump roughly half a turn, using the current scale as a guess,
            // in whichever direction stays in range.
            double halfTurn = swerve.getCalibration().scales[module] / 2;
            moveServo(servo + halfTurn <= 1 ? servo + halfTurn : servo - halfTurn);
            step = Step.TURN_HALF;
        } else if (b) {
            step = Step.MENU;
        }
    }

    private void turnHalf() {
        stopAllMotors();
        moveServo(servo + nudge());

        line("STEP 2 OF 3: " + SwerveDrive.describe(module));
        line("");
        line("Now the same wheel needs to turn HALF A TURN (180 degrees) and "
                + "point straight ahead again, the other way round. "
                + "It has jumped roughly there: fine-tune it with the D-pad.");
        line("");
        line("A pen mark on the wheel or module makes it easy to see it has flipped. "
                + "This step measures the servo scale, so line it up carefully.");
        line("");
        line("If the servo reaches 0.000 or 1.000 before the wheel gets there, "
                + "press B and line it up at the other end of the range in step 1.");
        line("");
        line("A: lined up, next step");
        line("B: back to step 1");
        line("");
        line(String.format(Locale.US, "Servo position: %.3f   (step 1: %.3f)", servo, firstPosition));
        if (warning != null) {
            line("");
            line(warning);
        }

        if (a) {
            double travel = Math.abs(servo - firstPosition);
            if (travel < MIN_HALF_TURN_TRAVEL) {
                warning = String.format(Locale.US,
                        "! The servo only moved %.3f from step 1, too little for half a turn. "
                                + "Check the wheel really is flipped round.", travel);
            } else {
                secondPosition = servo;
                warning = null;
                moveServo(firstPosition);
                step = Step.CHECK_DIRECTION;
            }
        } else if (b) {
            moveServo(firstPosition);
            warning = null;
            step = Step.POINT_FORWARD;
        }
    }

    private void checkDirection() {
        SwerveModule m = swerve.module(module);
        m.setRawPower(xHeld ? TEST_POWER : 0);

        line("STEP 3 OF 3: " + SwerveDrive.describe(module));
        line("");
        line("The wheel is back where you put it in step 1. Which way round is it?");
        line("");
        line("HOLD X to spin the wheel slowly, and watch the TOP of the wheel.");
        line("");
        line("Top moves toward the FRONT of the robot: press A");
        line("Top moves toward the BACK of the robot: press Y");
        line("");
        line("(On the ground, a wheel whose top moves forward drives the robot forward.)");
        line("");
        line("B: back to step 2");

        if (a || y) {
            m.setRawPower(0);
            double forward = a ? firstPosition : secondPosition;
            double other = a ? secondPosition : firstPosition;
            double[] measured = SwerveCalibration.fromMeasurements(forward, other);
            before = swerve.getCalibration();
            SwerveCalibration updated = before.with(module, measured[0], measured[1],
                    SwerveCalibration.file().getPath());
            swerve.setCalibration(updated);
            try {
                updated.save();
                saveMessage = "Saved to " + SwerveCalibration.file().getPath();
            } catch (IOException | RuntimeException e) {
                saveMessage = "! Couldn't save (" + e.getMessage() + "). "
                        + "These values work until this OpMode stops.";
            }
            step = Step.RESULT;
        } else if (b) {
            m.setRawPower(0);
            moveServo(secondPosition);
            step = Step.TURN_HALF;
        }
    }

    private void result() {
        stopAllMotors();
        // Show off the new calibration: the wheel should point straight ahead.
        swerve.module(module).steer(Math.PI / 2);

        SwerveCalibration c = swerve.getCalibration();
        boolean last = module == swerve.moduleCount() - 1;

        line(SwerveDrive.describe(module) + " CALIBRATED");
        line("");
        line(String.format(Locale.US, "Offset: %.4f   (was %.4f)", c.offsets[module], before.offsets[module]));
        line(String.format(Locale.US, "Scale:  %.4f   (was %.4f)", c.scales[module], before.scales[module]));
        line(String.format(Locale.US, "The servo's range covers %.0f degrees of wheel turn.",
                360 / c.scales[module]));
        if (!SwerveCalibration.scaleLooksRight(c.scales[module])) {
            line("! That scale looks wrong: it should be between "
                    + SwerveCalibration.MIN_SCALE + " and " + SwerveCalibration.MAX_SCALE
                    + ". Calibrate this module again.");
        }
        line("");
        line(saveMessage);
        line("");
        line("The wheel should now point straight ahead using the new values.");
        line("");
        line(last ? "A: test all wheels" : "A: calibrate the next module");
        line("B: back to the menu");
        line("Y: test all wheels");

        if (a) {
            if (last) {
                step = Step.TEST;
            } else {
                startModule(module + 1);
            }
        } else if (b) {
            step = Step.MENU;
        } else if (y) {
            step = Step.TEST;
        }
    }

    private void test() {
        double lx = gamepad1.left_stick_x;
        double ly = -gamepad1.left_stick_y;
        double rx = gamepad1.right_stick_x;
        if (Math.hypot(gamepad2.left_stick_x, gamepad2.left_stick_y) > Math.hypot(lx, ly)) {
            lx = gamepad2.left_stick_x;
            ly = -gamepad2.left_stick_y;
        }
        if (Math.abs(gamepad2.right_stick_x) > Math.abs(rx)) {
            rx = gamepad2.right_stick_x;
        }

        double[] angles = null;
        if (Math.hypot(lx, ly) >= STICK_THRESHOLD) {
            double angle = Math.atan2(ly, lx);
            angles = new double[]{angle, angle, angle, angle};
        } else if (Math.abs(rx) >= STICK_THRESHOLD) {
            // Right on the stick turns clockwise, as in the TeleOp.
            SwerveKinematics.ModuleState[] states = kinematics.toModuleStates(0, 0, -rx);
            angles = new double[states.length];
            for (int i = 0; i < states.length; i++) {
                angles[i] = states[i].angleRad;
            }
        }
        for (int i = 0; i < swerve.moduleCount(); i++) {
            SwerveModule m = swerve.module(i);
            if (angles == null) {
                m.setRawPower(0);
            } else {
                double direction = m.steer(angles[i]);
                m.setRawPower(xHeld ? TEST_POWER * direction : 0);
            }
        }

        line("TEST ALL WHEELS");
        line("");
        line("Left stick: all wheels point the way the stick points (up = front).");
        line("Right stick left / right: wheels point around a circle, to turn on the spot.");
        line("Let go: wheels stay where they are.");
        line("");
        line("Hold X as well to spin the wheels slowly. The top of every wheel should "
                + "move the way the stick points (for the right stick: clockwise, "
                + "seen from above, when pushed right).");
        line("");
        line("A wheel that points or spins the wrong way needs calibrating again. "
                + "If the turn-on-the-spot pattern looks wrong, check the motors and "
                + "servos are plugged into the right ports.");
        line("");
        line("A: wheels look right, next: measure driving distance");
        line("B: back to the menu");
        line("");
        for (int i = 0; i < swerve.moduleCount(); i++) {
            SwerveModule m = swerve.module(i);
            line(String.format(Locale.US, "Module %d: servo %.3f  power %5.2f",
                    i, m.getServoPosition(), m.getPower()));
        }

        if (a) {
            stopAllMotors();
            step = Step.DISTANCE_SETUP;
        } else if (b) {
            stopAllMotors();
            step = Step.MENU;
        }
    }

    private void distanceSetup() {
        stopAllMotors();
        if (dpadUp) distanceIn += 1;
        if (dpadDown) distanceIn = Math.max(6, distanceIn - 1);
        if (dpadRight) distanceIn += DEFAULT_DISTANCE_IN;
        if (dpadLeft) distanceIn = Math.max(DEFAULT_DISTANCE_IN, distanceIn - DEFAULT_DISTANCE_IN);

        line("MEASURE DRIVING DISTANCE");
        line("");
        line("This works out how many encoder ticks the drive motors count per inch, for odometry.");
        line("");
        line("1. Put the robot ON THE FIELD with its wheels on the tiles.");
        line("2. Face its front along a line of tile seams.");
        line("3. Pick a mark on the robot (like the front edge of the frame) and line it up with a seam.");
        line("");
        line(String.format(Locale.US, "Distance to drive: %.0f in (%.0f mm, %.1f tiles)",
                distanceIn, distanceIn * 25.4, distanceIn / DEFAULT_DISTANCE_IN));
        line("D-pad up / down: 1 in more / less");
        line("D-pad right / left: one tile more / less");
        line("");
        line("Tiles are nominally 24 in but real ones vary a little; a tape measure "
                + "is more exact. Driving further (2 or 3 tiles) gives a more accurate answer.");
        line("");
        line("A: ready (the wheels will turn to point straight ahead)");
        line("B: back to the menu");

        if (a) {
            for (int i = 0; i < swerve.moduleCount(); i++) {
                swerve.module(i).steer(Math.PI / 2);
            }
            imu.resetYaw();
            swerve.resetOdometry(0);
            map.clearTrail();
            step = Step.DISTANCE_DRIVE;
        } else if (b) {
            step = Step.MENU;
        }
    }

    private void distanceDrive() {
        double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        swerve.updateOdometry(headingDeg);

        double stick = -gamepad1.left_stick_y;
        if (Math.abs(gamepad2.left_stick_y) > Math.abs(stick)) {
            stick = -gamepad2.left_stick_y;
        }
        if (Math.abs(stick) < TeleOpDriver.STICK_DEADBAND) {
            swerve.stop();
        } else {
            // Straight ahead only, holding the starting heading.
            double omega = HeadingController.turnSpeed(0, headingDeg, DISTANCE_HEADING_KP, 0.1);
            swerve.drive(new DriveCommand(0, stick * DISTANCE_DRIVE_SPEED, omega));
        }

        double tpi = swerve.getCalibration().ticksPerInch;
        line("MEASURE DRIVING DISTANCE: DRIVE");
        line("");
        line(String.format(Locale.US, "Drive forward with the left stick (slowly) until the "
                + "mark on the robot is exactly %.0f in from where it started. "
                + "Back up a little if you overshoot.", distanceIn));
        line("");
        line("A: the mark is exactly there");
        line("B: cancel");
        line("");
        line(String.format(Locale.US, "Ticks counted: %.0f", swerve.getY() * tpi));
        line(String.format(Locale.US, "With the current setting that's %.1f in", swerve.getY()));
        line(String.format(Locale.US, "Sideways drift: %.1f in   heading %.1f", swerve.getX(), headingDeg));
        if (warning != null) {
            line("");
            line(warning);
        }

        if (a) {
            swerve.stop();
            double ticks = swerve.getY() * tpi;
            if (Math.abs(ticks) < MIN_DISTANCE_TICKS) {
                warning = "! The wheels hardly turned. Drive the robot the full distance, then press A.";
                return;
            }
            warning = null;
            before = swerve.getCalibration();
            SwerveCalibration updated = before.withTicksPerInch(ticks / distanceIn,
                    SwerveCalibration.file().getPath());
            swerve.setCalibration(updated);
            try {
                updated.save();
                saveMessage = "Saved to " + SwerveCalibration.file().getPath();
            } catch (IOException | RuntimeException e) {
                saveMessage = "! Couldn't save (" + e.getMessage() + "). "
                        + "This value works until this OpMode stops.";
            }
            step = Step.DISTANCE_RESULT;
        } else if (b) {
            swerve.stop();
            warning = null;
            step = Step.DISTANCE_SETUP;
        }
    }

    private void distanceResult() {
        stopAllMotors();
        double tpi = swerve.getCalibration().ticksPerInch;
        line("DRIVING DISTANCE MEASURED");
        line("");
        line(String.format(Locale.US, "%.2f ticks per inch (%.3f per mm)", tpi, tpi / 25.4));
        line(String.format(Locale.US, "Was %.2f per inch", before.ticksPerInch));
        if (tpi < 0) {
            line("");
            line("Negative means the encoders count down when the robot drives forward. "
                    + "That's fine: odometry uses the sign.");
        }
        line("");
        line(saveMessage);
        line("");
        line("To check it: in the TeleOp, press Y, drive a known distance and "
                + "watch the Position telemetry.");
        line("");
        line("A: measure again   B: back to the menu");

        if (a) {
            step = Step.DISTANCE_SETUP;
        } else if (b) {
            step = Step.MENU;
        }
    }

    // ---- Helpers -----------------------------------------------------------

    private void readButtons() {
        // Call each WasPressed once per loop on both gamepads: '|' not '||'.
        a = gamepad1.aWasPressed() | gamepad2.aWasPressed();
        b = gamepad1.bWasPressed() | gamepad2.bWasPressed();
        x = gamepad1.xWasPressed() | gamepad2.xWasPressed();
        y = gamepad1.yWasPressed() | gamepad2.yWasPressed();
        lb = gamepad1.leftBumperWasPressed() | gamepad2.leftBumperWasPressed();
        rb = gamepad1.rightBumperWasPressed() | gamepad2.rightBumperWasPressed();
        xHeld = gamepad1.x || gamepad2.x;
        dpadUp = gamepad1.dpadUpWasPressed() | gamepad2.dpadUpWasPressed();
        dpadDown = gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed();
        dpadLeft = gamepad1.dpadLeftWasPressed() | gamepad2.dpadLeftWasPressed();
        dpadRight = gamepad1.dpadRightWasPressed() | gamepad2.dpadRightWasPressed();
    }

    /** How far to move the servo this loop: one step per press, repeating after a short hold. */
    private double nudge() {
        double step;
        if (gamepad1.dpad_up || gamepad2.dpad_up) {
            step = COARSE_STEP;
        } else if (gamepad1.dpad_down || gamepad2.dpad_down) {
            step = -COARSE_STEP;
        } else if (gamepad1.dpad_right || gamepad2.dpad_right) {
            step = FINE_STEP;
        } else if (gamepad1.dpad_left || gamepad2.dpad_left) {
            step = -FINE_STEP;
        } else {
            dpadHeld = false;
            return 0;
        }
        double now = clock.seconds();
        if (!dpadHeld) {
            dpadHeld = true;
            dpadHeldSince = now;
            dpadLastRepeat = now;
            return step;
        }
        if (now - dpadHeldSince > 0.4 && now - dpadLastRepeat > 0.08) {
            dpadLastRepeat = now;
            return step;
        }
        return 0;
    }

    private void moveServo(double position) {
        servo = Math.max(0, Math.min(1, position));
        swerve.module(module).setRawServo(servo);
    }

    private void stopAllMotors() {
        for (int i = 0; i < swerve.moduleCount(); i++) {
            swerve.module(i).setRawPower(0);
        }
    }

    private void line(String text) {
        telemetry.addLine(text);
    }
}
