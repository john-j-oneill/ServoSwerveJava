package org.firstinspires.ftc.teamcode.swerve;

/**
 * Turns a whole-robot velocity into a heading and speed for each module.
 *
 * <p>Robot frame: +x is to the robot's right, +y is forward, and a positive
 * omega turns the robot counter-clockwise (seen from above).
 *
 * <p>This class uses no FTC classes, so it can be unit-tested on a laptop and
 * reused later (for example by a RoadRunner drive class).
 */
public final class SwerveKinematics {

    /** Where one module should point and how fast its wheel should spin. */
    public static final class ModuleState {
        /** Heading of the wheel's rolling direction, radians, 0 = +x (robot right). */
        public final double angleRad;
        /** Wheel speed, always zero or positive. */
        public final double speed;

        public ModuleState(double angleRad, double speed) {
            this.angleRad = angleRad;
            this.speed = speed;
        }
    }

    private final double[] moduleX;
    private final double[] moduleY;

    /**
     * @param positions each module's {x, y} position relative to the robot's
     *                  centre of rotation. The units set how strongly omega
     *                  turns the robot compared with strafing.
     */
    public SwerveKinematics(double[][] positions) {
        moduleX = new double[positions.length];
        moduleY = new double[positions.length];
        for (int i = 0; i < positions.length; i++) {
            moduleX[i] = positions[i][0];
            moduleY[i] = positions[i][1];
        }
    }

    public int moduleCount() {
        return moduleX.length;
    }

    /**
     * Each module's velocity is the robot's strafe velocity plus omega crossed
     * with the module's position: (vx - omega * y, vy + omega * x).
     * This is the blocks version's GetVelX/GetVelY, written out directly.
     */
    public ModuleState[] toModuleStates(double vx, double vy, double omega) {
        ModuleState[] states = new ModuleState[moduleX.length];
        for (int i = 0; i < states.length; i++) {
            double mvx = vx - omega * moduleY[i];
            double mvy = vy + omega * moduleX[i];
            states[i] = new ModuleState(Math.atan2(mvy, mvx), Math.hypot(mvx, mvy));
        }
        return states;
    }

    /**
     * If any module is asked for more than {@code maxSpeed}, scale every
     * module down by the same factor so the robot keeps the intended motion.
     */
    public static ModuleState[] desaturate(ModuleState[] states, double maxSpeed) {
        double fastest = 0;
        for (ModuleState s : states) {
            fastest = Math.max(fastest, s.speed);
        }
        if (fastest <= maxSpeed) {
            return states;
        }
        double scale = maxSpeed / fastest;
        ModuleState[] scaled = new ModuleState[states.length];
        for (int i = 0; i < states.length; i++) {
            scaled[i] = new ModuleState(states[i].angleRad, states[i].speed * scale);
        }
        return scaled;
    }
}
