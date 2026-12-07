package org.firstinspires.ftc.teamcode.swerve;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * A recorded drive: what the robot was told to do, sampled every loop.
 *
 * <p>Velocities are stored relative to the field (rotated by the robot's
 * heading at the time), alongside the heading and the odometry position. On
 * replay the recorded velocity is the starting point, rotated back by the
 * robot's actual heading; on top of that the robot is pulled toward the
 * recorded position and turned toward the recorded heading. Odometry isn't
 * perfect (wheel slip, servos with no feedback), so neither is the replay.
 *
 * <p>Saved as CSV, one sample per line. No FTC classes, so it can be
 * unit-tested on a laptop.
 */
public final class Recording {

    public static final String HEADER = "t,vx_field,vy_field,omega,heading_deg,x_in,y_in";

    /** How hard replay corrects toward the recorded heading and position. */
    public static final class Tuning {
        /** Extra turn per degree of heading error. */
        public double headingKp = 0.01;
        public double headingLimit = 0.3;
        /** Heading errors smaller than this are left alone, so the wheels don't twitch. */
        public double headingDeadbandDeg = 1.0;
        /** Extra drive power per inch of position error. */
        public double positionKp = 0.03;
        public double positionLimit = 0.3;
        /** Position errors smaller than this are left alone. */
        public double positionDeadbandIn = 0.5;
    }

    public static final class Sample {
        /** Seconds since the recording started. */
        public final double t;
        /** Velocity relative to the field, motor-power units. */
        public final double vxField;
        public final double vyField;
        /** Turn command, counter-clockwise positive. */
        public final double omega;
        /** Robot heading when the sample was taken, degrees. */
        public final double headingDeg;
        /** Odometry position, inches; NaN in recordings made before odometry. */
        public final double x;
        public final double y;

        public Sample(double t, double vxField, double vyField, double omega, double headingDeg,
                      double x, double y) {
            this.t = t;
            this.vxField = vxField;
            this.vyField = vyField;
            this.omega = omega;
            this.headingDeg = headingDeg;
            this.x = x;
            this.y = y;
        }

        public boolean hasPosition() {
            return !Double.isNaN(x) && !Double.isNaN(y);
        }
    }

    private final List<Sample> samples = new ArrayList<>();

    /** Records a robot-relative command, given the heading and position it was sent at. */
    public void add(double t, DriveCommand command, double headingDeg, double x, double y) {
        double[] field = DriveCommand.rotate(command.vx, command.vy, Math.toRadians(headingDeg));
        samples.add(new Sample(t, field[0], field[1], command.omega, headingDeg, x, y));
    }

    /** Records a command without a position. */
    public void add(double t, DriveCommand command, double headingDeg) {
        add(t, command, headingDeg, Double.NaN, Double.NaN);
    }

    public List<Sample> samples() {
        return Collections.unmodifiableList(samples);
    }

    public Sample last() {
        return samples.isEmpty() ? null : samples.get(samples.size() - 1);
    }

    public int size() {
        return samples.size();
    }

    public double duration() {
        return samples.isEmpty() ? 0 : samples.get(samples.size() - 1).t;
    }

    /** The last sample at or before {@code t}, or null before the first one. */
    public Sample sampleAt(double t) {
        int lo = 0;
        int hi = samples.size() - 1;
        Sample found = null;
        while (lo <= hi) {
            int mid = (lo + hi) >>> 1;
            if (samples.get(mid).t <= t) {
                found = samples.get(mid);
                lo = mid + 1;
            } else {
                hi = mid - 1;
            }
        }
        return found;
    }

    /**
     * What to send the drive on replay: the recorded velocity, plus a pull
     * toward the recorded position and heading.
     *
     * @param headingDeg the robot's actual heading now
     * @param x          the robot's odometry position now, inches (NaN to skip position correction)
     * @param y          likewise
     */
    public static DriveCommand replayCommand(Sample s, double headingDeg, double x, double y, Tuning k) {
        double fieldX = s.vxField;
        double fieldY = s.vyField;
        if (s.hasPosition() && !Double.isNaN(x) && !Double.isNaN(y)) {
            double ex = s.x - x;
            double ey = s.y - y;
            double distance = Math.hypot(ex, ey);
            if (distance >= k.positionDeadbandIn) {
                double pull = Math.min(k.positionKp * distance, k.positionLimit);
                fieldX += pull * ex / distance;
                fieldY += pull * ey / distance;
            }
        }
        double[] robot = DriveCommand.rotate(fieldX, fieldY, -Math.toRadians(headingDeg));

        double error = HeadingController.wrapDegrees(s.headingDeg - headingDeg);
        double correction = Math.abs(error) < k.headingDeadbandDeg
                ? 0 : HeadingController.turnSpeed(s.headingDeg, headingDeg, k.headingKp, k.headingLimit);
        return new DriveCommand(robot[0], robot[1], s.omega + correction);
    }

    /** Distance from a sample's recorded position, inches; 0 if either is unknown. */
    public static double positionError(Sample s, double x, double y) {
        if (!s.hasPosition() || Double.isNaN(x) || Double.isNaN(y)) {
            return 0;
        }
        return Math.hypot(s.x - x, s.y - y);
    }

    public String toCsv() {
        StringBuilder sb = new StringBuilder(HEADER).append('\n');
        for (Sample s : samples) {
            sb.append(String.format(Locale.US, "%.3f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f%n",
                    s.t, s.vxField, s.vyField, s.omega, s.headingDeg, s.x, s.y));
        }
        return sb.toString();
    }

    public static Recording fromCsv(String text) {
        Recording r = new Recording();
        for (String line : text.split("\\r?\\n")) {
            line = line.trim();
            if (line.isEmpty() || line.startsWith("#") || line.startsWith("t,")) {
                continue;
            }
            String[] f = line.split(",");
            if (f.length < 5) {
                throw new IllegalArgumentException("bad line: " + line);
            }
            // Recordings from before odometry have no x and y columns.
            double x = f.length >= 7 ? Double.parseDouble(f[5]) : Double.NaN;
            double y = f.length >= 7 ? Double.parseDouble(f[6]) : Double.NaN;
            r.samples.add(new Sample(Double.parseDouble(f[0]), Double.parseDouble(f[1]),
                    Double.parseDouble(f[2]), Double.parseDouble(f[3]), Double.parseDouble(f[4]),
                    x, y));
        }
        return r;
    }
}
