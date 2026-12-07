package org.firstinspires.ftc.teamcode.swerve;

/**
 * Proportional heading hold: the blocks version's AngleController.
 * No FTC classes, so it can be unit-tested on a laptop.
 */
public final class HeadingController {

    private HeadingController() {
    }

    /**
     * @param targetDeg   heading to hold, degrees, counter-clockwise positive
     * @param measuredDeg current heading, same convention
     * @param kP          turn speed per degree of error
     * @param limit       largest turn speed returned, either way
     * @return turn speed, positive = counter-clockwise
     */
    public static double turnSpeed(double targetDeg, double measuredDeg, double kP, double limit) {
        double output = wrapDegrees(targetDeg - measuredDeg) * kP;
        return Math.max(-limit, Math.min(limit, output));
    }

    /** Wraps an angle into [-180, 180] degrees, taking the short way round. */
    public static double wrapDegrees(double deg) {
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(deg)), Math.cos(Math.toRadians(deg))));
    }
}
