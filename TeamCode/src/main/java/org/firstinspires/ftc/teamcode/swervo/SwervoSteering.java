package org.firstinspires.ftc.teamcode.swervo;

/**
 * Steering math for a Swervo module: a continuous-rotation servo turns the
 * wheel 1:1 through a belt, and an AS5600 under a magnet in the servo pulley
 * reads the wheel's absolute angle as a voltage (0 V to its supply over one
 * turn). No SDK classes here, so it runs in the laptop unit tests.
 *
 * <p>Angles are in degrees. 0 is wherever ZERO says (straight ahead once set),
 * positive counter-clockwise seen from above.
 */
public final class SwervoSteering {

    private SwervoSteering() {
    }

    /** The AS5600's angle, 0 up to 360, from its output voltage and its full-scale voltage. */
    public static double sensorDegrees(double volts, double fullScaleVolts) {
        double turn = volts / fullScaleVolts;
        return wrap360(turn * 360.0);
    }

    /** The wheel's angle: the sensor's, less where straight ahead reads, with the sensor's sense (+1 or -1). */
    public static double wheelDegrees(double sensorDeg, double zeroDeg, int sensorSign) {
        return wrap180(sensorSign * (sensorDeg - zeroDeg));
    }

    /** -180 (exclusive) up to 180 (inclusive). */
    public static double wrap180(double deg) {
        double d = ((deg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
        return d == -180.0 ? 180.0 : d;
    }

    /** 0 (inclusive) up to 360 (exclusive). */
    public static double wrap360(double deg) {
        return ((deg % 360.0) + 360.0) % 360.0;
    }

    /** Where to turn to, and whether the wheel then has to run backwards. */
    public static final class Plan {
        /** Degrees still to turn (the shortest way), -90 to 90 when flipping is allowed. */
        public final double errorDeg;
        /** +1: drive forwards; -1: the wheel faces the other way, so run it backwards. */
        public final int driveSign;

        Plan(double errorDeg, int driveSign) {
            this.errorDeg = errorDeg;
            this.driveSign = driveSign;
        }
    }

    /**
     * The shortest turn from where the wheel points to where it should. With
     * flipping allowed, never more than a quarter turn: past 90 degrees it
     * aims at the opposite heading and runs the wheel backwards instead.
     */
    public static Plan plan(double currentDeg, double targetDeg, boolean allowFlip) {
        double error = wrap180(targetDeg - currentDeg);
        if (allowFlip && Math.abs(error) > 90.0) {
            return new Plan(wrap180(error + 180.0), -1);
        }
        return new Plan(error, 1);
    }

    /**
     * Servo power for a steering error: proportional, at least minPower once
     * outside the deadband (a hobby servo won't move at all below some
     * power), never more than maxPower, and zero inside the deadband.
     */
    public static double servoPower(double errorDeg, double kP, double minPower, double maxPower,
                                    double deadbandDeg) {
        if (Math.abs(errorDeg) <= deadbandDeg) {
            return 0.0;
        }
        double p = kP * errorDeg;
        double magnitude = Math.min(maxPower, Math.max(minPower, Math.abs(p)));
        return Math.copySign(magnitude, errorDeg);
    }

    /**
     * Servo power with damping: proportional to the error, less kD times how
     * fast the wheel is already turning (degrees a second, the same sense as
     * the angle), so it brakes as it nears the target instead of overshooting.
     * Pushing toward the target it's at least minPower (a hobby servo won't
     * move below some power); braking it may be anything up to maxPower. Zero
     * inside the deadband.
     */
    public static double pdPower(double errorDeg, double rateDegPerS, double kP, double kD,
                                 double minPower, double maxPower, double deadbandDeg) {
        if (Math.abs(errorDeg) <= deadbandDeg) {
            return 0.0;
        }
        double u = kP * errorDeg - kD * rateDegPerS;
        if (Math.signum(u) == Math.signum(errorDeg)) {
            u = Math.copySign(Math.max(minPower, Math.abs(u)), u);
        }
        return Math.max(-maxPower, Math.min(maxPower, u));
    }

    /** The change in angle between two readings, the short way round (for a rate). */
    public static double delta(double fromDeg, double toDeg) {
        return wrap180(toDeg - fromDeg);
    }
}
