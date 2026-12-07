package org.firstinspires.ftc.teamcode.swerve;

/**
 * Picks a servo position for a module heading, the way the blocks version's
 * ConvertToServo / UseAlt / CalcNearestAngle did.
 *
 * <p>The steering servo can't turn the module a full circle: with
 * {@code servoPerTurn} = 1.08, servo positions 0..1 cover 1 / 1.08 of a turn
 * (about 333 degrees).
 * Every heading can be reached either directly, or by pointing the module the
 * opposite way and running the wheel backwards. This picks whichever of the
 * two is reachable and closer to where the servo already is.
 *
 * <p>No FTC classes here, so it can be unit-tested on a laptop.
 */
public final class SteeringMath {

    private SteeringMath() {
    }

    /** A servo position and the wheel direction (+1 or -1) that goes with it. */
    public static final class Target {
        public final double servoPosition;
        public final double wheelDirection;

        Target(double servoPosition, double wheelDirection) {
            this.servoPosition = servoPosition;
            this.wheelDirection = wheelDirection;
        }
    }

    /**
     * Converts a heading in radians into fractions of a turn, the unit the
     * blocks version used. Its CalcAngle mapped -180..180 degrees onto 0..1
     * (so 0 degrees became 0.5), and the servo offsets were calibrated against
     * that, so the +0.5 stays.
     */
    public static double headingToTurns(double angleRad) {
        return angleRad / (2 * Math.PI) + 0.5;
    }

    /** Servo position for a module heading in turns (ConvertToServo). May be above 1 if unreachable. */
    public static double turnsToServo(double turns, double offset, double servoPerTurn) {
        return wrap01(turns + offset) * servoPerTurn;
    }

    /**
     * The inverse of turnsToServo plus headingToTurns: which way a wheel at
     * this servo position points, in radians.
     */
    public static double servoToHeading(double servo, double offset, double servoPerTurn) {
        double turns = wrap01(servo / servoPerTurn - offset);
        return (turns - 0.5) * 2 * Math.PI;
    }

    /**
     * @param currentServo where the servo was last told to go, or NaN if unknown
     * @param angleRad     heading the wheel should roll along
     * @param offset       this module's calibration offset, in turns
     * @param servoPerTurn servo position range used by one full module turn
     */
    public static Target choose(double currentServo, double angleRad, double offset, double servoPerTurn) {
        double turns = headingToTurns(angleRad);
        double direct = turnsToServo(turns, offset, servoPerTurn);
        double flipped = turnsToServo(turns + 0.5, offset, servoPerTurn);

        boolean useFlipped;
        if (direct > 1) {
            useFlipped = true;
        } else if (flipped > 1 || Double.isNaN(currentServo)) {
            // Fix over the blocks version: it could pick a flipped position
            // above 1, which the servo clips, leaving the wheel pointed wrong.
            useFlipped = false;
        } else {
            useFlipped = Math.abs(direct - currentServo) > Math.abs(flipped - currentServo);
        }

        return useFlipped ? new Target(flipped, -1) : new Target(direct, 1);
    }

    /** x modulo 1, always in [0, 1). */
    static double wrap01(double x) {
        double r = x % 1.0;
        return r < 0 ? r + 1.0 : r;
    }
}
