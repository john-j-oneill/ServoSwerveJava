package org.firstinspires.ftc.teamcode.swerve;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.Locale;

/**
 * Runs through the drivetrain's moves on its own, with no gamepad, saying on
 * the Driver Station (and FTC Dashboard) what you should see at each step.
 * On a box, wheels off the ground, it checks the steering and wheel
 * directions. On the floor (it needs about 5 x 5 feet, starting a little
 * back and left of the middle, facing forward; the turn-on-the-spot step
 * really turns it, which changes where the arcs go) it also tests odometry: the last step
 * drives back to where it started using odometry alone, so mark the start
 * with tape and see how close it gets.
 *
 * <p>An Autonomous, as it needs no gamepad. It takes 29.5 seconds, so it
 * finishes inside the Driver Station's 30-second autonomous timer.
 */
@Config("Swerve Self Test")
@Autonomous(name = "Swerve Self Test", group = "Swerve")
public class SwerveSelfTest extends LinearOpMode {

    public static double TEST_SPEED = 0.15;
    /** The return to the start: top speed, push per inch off, and when it counts as there. */
    public static double RETURN_SPEED = 0.25;
    public static double RETURN_KP = 0.03;
    public static double RETURN_TOLERANCE_IN = 0.5;
    public static double RETURN_TOLERANCE_DEG = 2;

    private static final class Step {
        final String name;
        final String expect;
        final double seconds;

        Step(String name, String expect, double seconds) {
            this.name = name;
            this.expect = expect;
            this.seconds = seconds;
        }
    }

    private static final Step[] STEPS = {
            new Step("Point forward", "All four wheels point straight ahead. Wheels don't spin.", 2.5),
            new Step("Point sideways", "All four wheels point straight left-right.", 2.5),
            new Step("Point for turning", "The wheels make a diamond, each at 45 degrees, "
                    + "ready to spin the robot on the spot.", 2.5),
            new Step("Drive forward", "All wheels point ahead and spin with their TOPS moving toward "
                    + "the FRONT of the robot.", 3),
            new Step("Drive right", "All wheels point sideways, tops moving toward the robot's RIGHT.", 3),
            new Step("Turn left on the spot", "Diamond pattern; seen from above, every wheel's top "
                    + "moves counter-clockwise round the robot.", 3),
            new Step("Arc left (dance mat corner)", "Starts like driving forward, then all wheels sweep "
                    + "round to the LEFT together at 45 degrees a second, still spinning.", 4),
            new Step("Arc right (dance mat corner)", "The same, sweeping to the RIGHT.", 4),
            new Step("Return to start", "On the floor, the robot drives back to where it started and "
                    + "turns to face the way it started, using odometry alone. On a box, the wheels "
                    + "just point and spin toward where it thinks the start is.", 5),
    };

    @Override
    public void runOpMode() {
        telemetry = Dashboard.wrap(telemetry);
        SwerveDrive swerve = new SwerveDrive(hardwareMap);
        DashboardMap map = new DashboardMap(swerve);
        IMU imu = SwerveDrive.initImu(hardwareMap);

        telemetry.addLine("SWERVE SELF TEST");
        telemetry.addLine();
        telemetry.addLine("On a box (wheels off the ground) to check steering, or on the "
                + "floor to test odometry too: it needs about 5 x 5 feet, starting a little "
                + "back and left of the middle, facing forward. Mark the start with tape.");
        telemetry.addLine();
        telemetry.addLine("No gamepad needed: press START and watch.");
        telemetry.addLine();
        telemetry.addData("Calibration", swerve.getCalibration().source);
        telemetry.update();
        waitForStart();
        imu.resetYaw();
        swerve.resetOdometry(0);

        ElapsedTime clock = new ElapsedTime();
        for (int i = 0; i < STEPS.length && opModeIsActive(); i++) {
            Step step = STEPS[i];
            clock.reset();
            double startHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            while (opModeIsActive() && clock.seconds() < step.seconds) {
                double t = clock.seconds();
                double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
                swerve.updateOdometry(headingDeg);
                switch (i) {
                    case 0: pointAll(swerve, Math.PI / 2); break;
                    case 1: pointAll(swerve, 0); break;
                    case 2: pointForTurning(swerve); break;
                    case 3: swerve.drive(0, TEST_SPEED, 0); break;
                    case 4: swerve.drive(TEST_SPEED, 0, 0); break;
                    case 5: swerve.drive(0, 0, TEST_SPEED); break;
                    case 6:
                        swerve.drive(DanceSwerveTeleOp.arcCommand(t, 1, startHeading, headingDeg, TEST_SPEED));
                        break;
                    case 7:
                        swerve.drive(DanceSwerveTeleOp.arcCommand(t, -1, startHeading, headingDeg, TEST_SPEED));
                        break;
                    default:
                        swerve.drive(returnToStart(swerve.getX(), swerve.getY(), headingDeg));
                        break;
                }

                telemetry.addLine(String.format(Locale.US, "STEP %d OF %d: %s  (%.1f s)",
                        i + 1, STEPS.length, step.name, step.seconds - t));
                telemetry.addLine();
                telemetry.addLine("You should see: " + step.expect);
                telemetry.addLine();
                for (int m = 0; m < swerve.moduleCount(); m++) {
                    SwerveModule module = swerve.module(m);
                    telemetry.addData(SwerveDrive.describe(m), "servo %.3f  power %5.2f",
                            module.getServoPosition(), module.getPower());
                }
                telemetry.addData("Heading", "%.1f", headingDeg);
                telemetry.addData("Odometry", "x %.1f in, y %.1f in from the start",
                        swerve.getX(), swerve.getY());
                telemetry.update();
                map.update(headingDeg);
            }
            swerve.stop();
        }

        swerve.stop();
        double endX = swerve.getX();
        double endY = swerve.getY();
        double endHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        while (opModeIsActive()) {
            telemetry.addLine("SELF TEST DONE");
            telemetry.addLine();
            telemetry.addLine(String.format(Locale.US, "Odometry thinks the robot ended %.1f in "
                    + "from the start (x %.1f, y %.1f), heading %.1f.",
                    Math.hypot(endX, endY), endX, endY, endHeading));
            telemetry.addLine("On the floor, measure how far it really is from the tape mark: "
                    + "the difference is how far odometry drifted over the test.");
            telemetry.addLine();
            telemetry.addLine("If a wheel pointed or spun the wrong way, run Calibrate Swerve. "
                    + "If the turning diamond looked wrong, check the motors and servos are in "
                    + "the right ports. Press stop, then init again to repeat.");
            telemetry.update();
        }
    }

    /** Drives toward the start (0, 0, heading 0) using odometry; stops once there. */
    static DriveCommand returnToStart(double x, double y, double headingDeg) {
        if (Math.hypot(x, y) < RETURN_TOLERANCE_IN
                && Math.abs(HeadingController.wrapDegrees(headingDeg)) < RETURN_TOLERANCE_DEG) {
            return DriveCommand.STOP;
        }
        Recording.Tuning k = new Recording.Tuning();
        k.positionKp = RETURN_KP;
        k.positionLimit = RETURN_SPEED;
        k.positionDeadbandIn = RETURN_TOLERANCE_IN;
        k.headingLimit = RETURN_SPEED / 2;
        k.headingDeadbandDeg = RETURN_TOLERANCE_DEG;
        Recording.Sample start = new Recording.Sample(0, 0, 0, 0, 0, 0, 0);
        return Recording.replayCommand(start, headingDeg, x, y, k);
    }

    private static void pointAll(SwerveDrive swerve, double angleRad) {
        for (int i = 0; i < swerve.moduleCount(); i++) {
            swerve.module(i).steer(angleRad);
            swerve.module(i).setRawPower(0);
        }
    }

    private static void pointForTurning(SwerveDrive swerve) {
        for (int i = 0; i < swerve.moduleCount(); i++) {
            double[] p = SwerveDrive.MODULE_POSITIONS[i];
            swerve.module(i).steer(Math.atan2(p[0], -p[1]));
            swerve.module(i).setRawPower(0);
        }
    }
}
