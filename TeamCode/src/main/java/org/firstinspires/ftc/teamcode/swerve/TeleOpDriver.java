package org.firstinspires.ftc.teamcode.swerve;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Turns a gamepad into drive commands, the way the Blocks version did. Shared
 * by the TeleOp and Record Auto, so recordings drive exactly like TeleOp.
 *
 * <ul>
 *   <li>Left stick: strafe. Right stick X: turn.</li>
 *   <li>Hold left trigger: fast mode (0.5 instead of 0.1).</li>
 *   <li>Hold right trigger: field-centric. The left stick strafes relative to
 *       the field and the right stick points the robot (LED blue; green
 *       otherwise).</li>
 * </ul>
 *
 * <p>The public static numbers can be changed live from FTC Dashboard's
 * Configuration panel while an OpMode runs (they reset when the app restarts).
 */
@Config("Swerve TeleOp")
public class TeleOpDriver {

    public static double SLOW_SPEED = 0.1;
    public static double FAST_SPEED = 0.5;
    public static double HEADING_KP = 0.01;
    public static double STICK_DEADBAND = 0.1;

    /**
     * In field-centric mode, the robot turns so its heading matches the right
     * stick's angle. As in the blocks version, heading 0 is how the robot
     * faced when the IMU was reset, and stick angle 0 is pushing right. So
     * pushing the stick right keeps the robot facing its starting direction,
     * and pushing it up turns the robot 90 degrees left. Set this to -90 to
     * make the front of the robot point where the stick points instead.
     */
    public static double STICK_TO_HEADING_OFFSET_DEG = 0;

    private double targetHeadingDeg = 0;
    private Boolean ledShowsFieldCentric = null;
    private boolean fieldCentric = false;

    /** Call when the IMU heading is reset, so field-centric mode doesn't swing round. */
    public void setTargetHeading(double deg) {
        targetHeadingDeg = deg;
    }

    public boolean isFieldCentric() {
        return fieldCentric;
    }

    /** True if either stick is pushed past the deadband. */
    public static boolean sticksMoved(Gamepad g) {
        return Math.hypot(g.left_stick_x, g.left_stick_y) >= STICK_DEADBAND
                || Math.hypot(g.right_stick_x, g.right_stick_y) >= STICK_DEADBAND;
    }

    public DriveCommand update(Gamepad g, double headingDeg) {
        double maxSpeed = g.left_trigger > 0.5 ? FAST_SPEED : SLOW_SPEED;
        fieldCentric = g.right_trigger > 0.5;

        // Sticks, with up = +y.
        double leftX = g.left_stick_x;
        double leftY = -g.left_stick_y;
        double rightX = g.right_stick_x;
        double rightY = -g.right_stick_y;

        double vx;
        double vy;
        double omega;
        if (fieldCentric) {
            if (Math.hypot(rightX, rightY) >= STICK_DEADBAND) {
                targetHeadingDeg = Math.toDegrees(Math.atan2(rightY, rightX))
                        + STICK_TO_HEADING_OFFSET_DEG;
            }
            omega = HeadingController.turnSpeed(targetHeadingDeg, headingDeg,
                    HEADING_KP, maxSpeed / 2);

            double magnitude = Math.hypot(leftX, leftY);
            if (magnitude >= STICK_DEADBAND) {
                // Rotate the field-relative stick direction into the robot frame.
                double angle = Math.atan2(leftY, leftX) - Math.toRadians(headingDeg);
                vx = Math.cos(angle) * magnitude * maxSpeed;
                vy = Math.sin(angle) * magnitude * maxSpeed;
            } else {
                vx = 0;
                vy = 0;
            }
        } else {
            vx = leftX * maxSpeed;
            vy = leftY * maxSpeed;
            omega = -rightX * maxSpeed / 2;
        }

        if (ledShowsFieldCentric == null || ledShowsFieldCentric != fieldCentric) {
            if (fieldCentric) {
                g.setLedColor(0, 0, 1, Gamepad.LED_DURATION_CONTINUOUS);
            } else {
                g.setLedColor(0, 1, 0, Gamepad.LED_DURATION_CONTINUOUS);
            }
            ledShowsFieldCentric = fieldCentric;
        }

        return new DriveCommand(vx, vy, omega);
    }
}
