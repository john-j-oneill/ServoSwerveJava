package org.firstinspires.ftc.teamcode.swerve;

/**
 * A whole-robot velocity command: strafe right (vx), forward (vy) and turn
 * counter-clockwise (omega), in motor-power units. No FTC classes.
 */
public final class DriveCommand {
    public static final DriveCommand STOP = new DriveCommand(0, 0, 0);

    public final double vx;
    public final double vy;
    public final double omega;

    public DriveCommand(double vx, double vy, double omega) {
        this.vx = vx;
        this.vy = vy;
        this.omega = omega;
    }

    /** Rotates (x, y) counter-clockwise by {@code angleRad}. */
    public static double[] rotate(double x, double y, double angleRad) {
        double c = Math.cos(angleRad);
        double s = Math.sin(angleRad);
        return new double[]{x * c - y * s, x * s + y * c};
    }
}
