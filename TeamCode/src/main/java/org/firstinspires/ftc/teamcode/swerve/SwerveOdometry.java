package org.firstinspires.ftc.teamcode.swerve;

/**
 * Tracks the robot's position from the drive encoders, the direction each
 * wheel points and the IMU heading. No FTC classes, so it can be unit-tested.
 *
 * <p>Each loop, every wheel has rolled some distance along the way it points.
 * Averaging those four moves gives the robot's move in its own frame (on a
 * symmetric robot, turning on the spot averages out to zero). That's rotated
 * onto the field by the IMU heading and added up.
 *
 * <p>The field frame is the robot frame at the last reset: +x to the robot's
 * starting right, +y to its starting front, in inches.
 *
 * <p>It can't be perfect: wheels slip, and the wheel directions come from
 * where the servos were told to go, not from a sensor.
 */
public class SwerveOdometry {

    private double x;
    private double y;
    private double lastHeadingDeg;
    private double[] lastTicks;

    /** Puts the robot at (0, 0) and takes the current encoders as the baseline. */
    public void reset(double[] ticks, double headingDeg) {
        x = 0;
        y = 0;
        lastTicks = ticks.clone();
        lastHeadingDeg = headingDeg;
    }

    /**
     * @param ticks        each drive motor's encoder count
     * @param wheelHeading which way each wheel points, radians, robot frame
     * @param headingDeg   IMU heading
     * @param ticksPerInch encoder ticks per inch of wheel travel
     */
    public void update(double[] ticks, double[] wheelHeading, double headingDeg, double ticksPerInch) {
        if (lastTicks == null) {
            reset(ticks, headingDeg);
            return;
        }
        double sumX = 0;
        double sumY = 0;
        for (int i = 0; i < ticks.length; i++) {
            double inches = (ticks[i] - lastTicks[i]) / ticksPerInch;
            sumX += inches * Math.cos(wheelHeading[i]);
            sumY += inches * Math.sin(wheelHeading[i]);
        }
        // Rotate by the heading halfway through the move.
        double midHeadingDeg = lastHeadingDeg
                + HeadingController.wrapDegrees(headingDeg - lastHeadingDeg) / 2;
        double[] field = DriveCommand.rotate(sumX / ticks.length, sumY / ticks.length,
                Math.toRadians(midHeadingDeg));
        x += field[0];
        y += field[1];
        lastTicks = ticks.clone();
        lastHeadingDeg = headingDeg;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }
}
