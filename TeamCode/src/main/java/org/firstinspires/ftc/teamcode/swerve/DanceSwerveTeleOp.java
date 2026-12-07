package org.firstinspires.ftc.teamcode.swerve;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.ArrayList;
import java.util.List;

/**
 * Java port of the DanceSwerve blocks OpMode, for outreach: visitors drive
 * with a USB dance mat as gamepad 1, while a team member on gamepad 2 sets
 * the speed and can take over.
 *
 * <p>Dance mat (gamepad 1). The mat's arrows show up as buttons; on our mat:
 * <ul>
 *   <li>B: forward, A: back, X: left, Y: right (pressing two gives a diagonal)</li>
 *   <li>Bottom corners (bumpers): turn left / right on the spot</li>
 *   <li>Top corners: drive in an arc to the left / right while the robot
 *       keeps facing the same way, which only swerve can do. Held long
 *       enough, it drives a full circle without turning</li>
 * </ul>
 * Which buttons the top corners are is a guess until tried: see
 * topLeftCorner() and topRightCorner(). Telemetry lists every gamepad 1
 * button that's held, to find out.
 *
 * <p>Team member (gamepad 2):
 * <ul>
 *   <li>Left trigger: speed, from 0.1 up to 0.5 when pulled all the way</li>
 *   <li>Hold right trigger: take over. Left stick strafes, right stick turns,
 *       and the mat is ignored (LED blue; green while the mat drives)</li>
 *   <li>X: field-centric on / off for the mat's arrows. On, "forward" on the
 *       mat is always away from where the robot faced at the last reset,
 *       however the robot has turned since; easier for kids</li>
 *   <li>Y: reset the heading, so the way the robot faces now is "forward",
 *       and clear the trail on FTC Dashboard's map</li>
 * </ul>
 */
@Config("Swerve Dance Mat")
@TeleOp(name = "Dance Swerve (Java)", group = "Swerve")
public class DanceSwerveTeleOp extends LinearOpMode {

    public static double MIN_SPEED = 0.1;
    public static double TRIGGER_THRESHOLD = 0.2;
    /**
     * How fast an arc's direction of travel sweeps round: 45 degrees a
     * second is a full circle in 8 seconds. Bigger makes a tighter circle.
     */
    public static double ARC_DEG_PER_SECOND = 45;
    public static double HEADING_KP = 0.01;

    /*
     * Our mat's bottom corners are the bumpers, so the top corners are
     * probably the triggers. Change these to whatever the "Mat" telemetry
     * shows when you step on them.
     */
    static boolean topLeftCorner(Gamepad mat) {
        return mat.left_trigger > TRIGGER_THRESHOLD;
    }

    static boolean topRightCorner(Gamepad mat) {
        return mat.right_trigger > TRIGGER_THRESHOLD;
    }

    @Override
    public void runOpMode() {
        telemetry = Dashboard.wrap(telemetry);
        SwerveDrive swerve = new SwerveDrive(hardwareMap);
        DashboardMap map = new DashboardMap(swerve);
        IMU imu = SwerveDrive.initImu(hardwareMap);
        ElapsedTime runtime = new ElapsedTime();
        Boolean ledShowsOverride = null;
        boolean fieldCentric = false;
        ElapsedTime arcClock = new ElapsedTime();
        int arcDirection = 0;  // +1 left, -1 right, 0 not arcing
        double arcStartHeading = 0;

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Calibration", swerve.getCalibration().source);
        telemetry.update();
        waitForStart();
        runtime.reset();
        imu.resetYaw();
        swerve.resetOdometry(0);

        while (opModeIsActive()) {
            if (gamepad2.y) {
                imu.resetYaw();
                swerve.resetOdometry(0);
                map.clearTrail();
            }
            if (gamepad2.xWasPressed()) {
                fieldCentric = !fieldCentric;
            }
            double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            swerve.updateOdometry(headingDeg);
            double maxSpeed = gamepad2.left_trigger > TRIGGER_THRESHOLD
                    ? gamepad2.left_trigger / 2 : MIN_SPEED;
            boolean override = gamepad2.right_trigger > 0.5;

            boolean arcLeft = topLeftCorner(gamepad1);
            boolean arcRight = topRightCorner(gamepad1);
            int arc = override || arcLeft == arcRight ? 0 : (arcLeft ? 1 : -1);
            if (arc != arcDirection) {
                // A new arc starts heading forward and holds this heading.
                arcClock.reset();
                arcStartHeading = headingDeg;
                arcDirection = arc;
            }

            DriveCommand command;
            if (override) {
                command = new DriveCommand(gamepad2.left_stick_x * maxSpeed,
                        -gamepad2.left_stick_y * maxSpeed,
                        -gamepad2.right_stick_x * maxSpeed / 2);
                telemetry.addLine("Controller override");
            } else if (arc != 0) {
                command = arcCommand(arcClock.seconds(), arc, arcStartHeading, headingDeg, maxSpeed);
                telemetry.addLine(arc > 0 ? "Arcing left" : "Arcing right");
            } else {
                command = matCommand(gamepad1, maxSpeed, fieldCentric, headingDeg);
                telemetry.addLine(fieldCentric ? "Mat drives (field-centric)" : "Mat drives");
            }
            swerve.drive(command);
            map.update(headingDeg);

            if (ledShowsOverride == null || ledShowsOverride != override) {
                if (override) {
                    gamepad2.setLedColor(0, 0, 1, Gamepad.LED_DURATION_CONTINUOUS);
                } else {
                    gamepad2.setLedColor(0, 1, 0, Gamepad.LED_DURATION_CONTINUOUS);
                }
                ledShowsOverride = override;
            }

            telemetry.addData("Mat", heldButtons(gamepad1));
            telemetry.addData("Speed", "%4.2f   field-centric %s (gamepad 2 X)",
                    maxSpeed, fieldCentric ? "ON" : "off");
            telemetry.addData("Strafe", "%4.2f, %4.2f", command.vx, command.vy);
            telemetry.addData("Turn", "%4.2f", command.omega);
            telemetry.addData("Yaw", "%4.2f", headingDeg);
            telemetry.addData("Position", "x %.1f in, y %.1f in", swerve.getX(), swerve.getY());
            telemetry.addData("Status", "Driving Run Time: " + runtime);
            telemetry.update();
        }
    }

    /**
     * An arc: the direction of travel starts at the robot's front and sweeps
     * round at ARC_DEG_PER_SECOND, while the robot holds the heading it had
     * when the arc started.
     *
     * @param t         seconds since the arc started
     * @param direction +1 to arc left, -1 to arc right
     */
    static DriveCommand arcCommand(double t, int direction, double startHeadingDeg,
                                   double headingDeg, double maxSpeed) {
        // Direction of travel on the field: the robot's front at the start
        // (+90 degrees in the robot frame), swept round over time.
        double travelDeg = startHeadingDeg + 90 + direction * ARC_DEG_PER_SECOND * t;
        double[] robot = DriveCommand.rotate(maxSpeed, 0, Math.toRadians(travelDeg - headingDeg));
        double omega = HeadingController.turnSpeed(startHeadingDeg, headingDeg, HEADING_KP, maxSpeed / 2);
        return new DriveCommand(robot[0], robot[1], omega);
    }

    /** What the mat's arrows and bottom corners ask for. */
    static DriveCommand matCommand(Gamepad mat, double maxSpeed, boolean fieldCentric, double headingDeg) {
        double vx = 0;
        double vy = 0;
        double omega = 0;
        // As in Blocks, if both of a pair are held, the second wins.
        if (mat.a) vy = -maxSpeed;
        if (mat.b) vy = maxSpeed;
        if (mat.x) vx = -maxSpeed;
        if (mat.y) vx = maxSpeed;
        if (mat.left_bumper) omega = maxSpeed / 2;
        if (mat.right_bumper) omega = -maxSpeed / 2;
        if (fieldCentric) {
            double[] robot = DriveCommand.rotate(vx, vy, -Math.toRadians(headingDeg));
            vx = robot[0];
            vy = robot[1];
        }

        return new DriveCommand(vx, vy, omega);
    }

    /**
     * Every button held on a gamepad, by its Xbox-style name. (The SDK's
     * PlayStation names are the same buttons: cross is A, circle is B,
     * square is X, triangle is Y, share is back, options is start.)
     */
    static String heldButtons(Gamepad g) {
        List<String> held = new ArrayList<>();
        if (g.a) held.add("A");
        if (g.b) held.add("B");
        if (g.x) held.add("X");
        if (g.y) held.add("Y");
        if (g.dpad_up) held.add("dpad up");
        if (g.dpad_down) held.add("dpad down");
        if (g.dpad_left) held.add("dpad left");
        if (g.dpad_right) held.add("dpad right");
        if (g.left_bumper) held.add("left bumper");
        if (g.right_bumper) held.add("right bumper");
        if (g.left_trigger > TRIGGER_THRESHOLD) held.add("left trigger");
        if (g.right_trigger > TRIGGER_THRESHOLD) held.add("right trigger");
        if (g.back) held.add("back");
        if (g.start) held.add("start");
        if (g.guide) held.add("guide");
        if (g.left_stick_button) held.add("left stick button");
        if (g.right_stick_button) held.add("right stick button");
        if (g.touchpad) held.add("touchpad");
        if (Math.hypot(g.left_stick_x, g.left_stick_y) > TRIGGER_THRESHOLD) held.add("left stick");
        if (Math.hypot(g.right_stick_x, g.right_stick_y) > TRIGGER_THRESHOLD) held.add("right stick");
        if (held.isEmpty()) {
            return "(nothing)";
        }
        // Not String.join: Control Hubs run Android 7, which doesn't have it.
        StringBuilder sb = new StringBuilder();
        for (String name : held) {
            if (sb.length() > 0) sb.append(", ");
            sb.append(name);
        }
        return sb.toString();
    }
}
