package org.firstinspires.ftc.teamcode.swerve;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayDeque;
import java.util.Iterator;

/**
 * Draws the robot on FTC Dashboard's field view: where odometry thinks it is,
 * which way it faces (black outline, red line to the front; the heading comes
 * from the IMU, so a robot on a box never turns on the map), a trail of where it's been, and an arrow on each wheel
 * showing which way it points and how hard it's driving. Optionally also a
 * recorded path, for Record Auto and Replay Auto.
 *
 * <p>Call update() once per loop, after SwerveDrive.updateOdometry() and
 * drive(). Does nothing when {@link Dashboard#ENABLED} is false.
 *
 * <p>Odometry measures from where the robot was at the last reset, with +y
 * the way it faced. MAP_START_* put that spot and direction on the field
 * picture; change them live from the Configuration panel if the map looks
 * rotated or you want the robot drawn where it really starts.
 */
@Config("Swerve Map")
public class DashboardMap {

    /** Where the robot starts on the field picture, inches from its centre. */
    public static double MAP_START_X_IN = 0;
    public static double MAP_START_Y_IN = 0;
    /** Turns the whole drawing; 90 or -90 if forward looks sideways. */
    public static double MAP_ROTATION_DEG = 0;
    /** Robot frame size, and the distance between module centres along a side. */
    public static double ROBOT_SIZE_IN = 14;
    public static double WHEEL_BASE_IN = 9.2;
    /** Wheel arrow length at full power; a stopped wheel shows as a short line. */
    public static double ARROW_IN_AT_FULL_POWER = 30;
    public static int TRAIL_POINTS = 500;
    public static double TRAIL_SPACING_IN = 0.5;
    /** How often to send a picture; more often costs loop time. */
    public static double SEND_EVERY_SECONDS = 0.05;
    /**
     * Off: a plain field of grey tiles. On: the Dashboard's own picture of
     * a season's field.
     */
    public static boolean SHOW_FIELD_IMAGE = false;
    /** FTC field: 6 x 6 tiles of 24 inches. */
    public static double FIELD_SIZE_IN = 144;
    public static double TILE_SIZE_IN = 24;

    private final SwerveDrive swerve;
    private final ArrayDeque<double[]> trail = new ArrayDeque<>();
    private double[] pathX;
    private double[] pathY;
    private final ElapsedTime sendClock = new ElapsedTime();

    public DashboardMap(SwerveDrive swerve) {
        this.swerve = swerve;
    }

    /** Also draw this recording's path, or null for none. */
    public void setRecordedPath(Recording recording) {
        if (recording == null || !recording.last().hasPosition()) {
            pathX = null;
            pathY = null;
            return;
        }
        int n = recording.size();
        pathX = new double[n];
        pathY = new double[n];
        int i = 0;
        for (Recording.Sample s : recording.samples()) {
            pathX[i] = s.x;
            pathY[i] = s.y;
            i++;
        }
    }

    /** Forget the trail, e.g. after the odometry is reset. */
    public void clearTrail() {
        trail.clear();
    }

    public void update(double headingDeg) {
        if (!Dashboard.ENABLED) {
            return;
        }
        double x = swerve.getX();
        double y = swerve.getY();
        double[] lastPoint = trail.peekLast();
        if (lastPoint == null || Math.hypot(x - lastPoint[0], y - lastPoint[1]) >= TRAIL_SPACING_IN) {
            trail.addLast(new double[]{x, y});
            while (trail.size() > Math.max(2, TRAIL_POINTS)) {
                trail.removeFirst();
            }
        }
        if (sendClock.seconds() < SEND_EVERY_SECONDS) {
            return;
        }
        sendClock.reset();

        // false: leave out the Dashboard's season field picture.
        TelemetryPacket packet = new TelemetryPacket(SHOW_FIELD_IMAGE);
        Canvas c = packet.fieldOverlay();
        if (!SHOW_FIELD_IMAGE) {
            drawTiles(c);
        }

        if (pathX != null) {
            c.setStroke("#9e9e9e");
            c.setStrokeWidth(1);
            strokePath(c, pathX, pathY);
        }

        if (trail.size() >= 2) {
            double[] tx = new double[trail.size()];
            double[] ty = new double[trail.size()];
            int i = 0;
            for (Iterator<double[]> it = trail.iterator(); it.hasNext(); i++) {
                double[] p = it.next();
                tx[i] = p[0];
                ty[i] = p[1];
            }
            c.setStroke("#2196f3");
            c.setStrokeWidth(1);
            strokePath(c, tx, ty);
        }

        // The robot's frame, and a line to its front.
        double[][] outline = robotOutline(x, y, headingDeg, ROBOT_SIZE_IN);
        double[] ox = new double[4];
        double[] oy = new double[4];
        for (int k = 0; k < 4; k++) {
            double[] f = toField(outline[k][0], outline[k][1]);
            ox[k] = f[0];
            oy[k] = f[1];
        }
        c.setStroke("#000000");
        c.setStrokeWidth(2);
        c.strokePolygon(ox, oy);
        double[] front = robotToOdometry(0, ROBOT_SIZE_IN / 2, x, y, headingDeg);
        c.setStroke("#f44336");
        c.setStrokeWidth(3);
        strokeLine(c, x, y, front[0], front[1]);

        // Each wheel: a short line along the way it points, plus an arrow
        // the way it's driving, as long as its power.
        for (int m = 0; m < swerve.moduleCount(); m++) {
            SwerveModule module = swerve.module(m);
            double[] p = SwerveDrive.MODULE_POSITIONS[m];
            double[] centre = robotToOdometry(p[0] * WHEEL_BASE_IN / 2, p[1] * WHEEL_BASE_IN / 2,
                    x, y, headingDeg);
            double wheelAngle = module.estimatedWheelHeading() + Math.toRadians(headingDeg);
            double dx = Math.cos(wheelAngle);
            double dy = Math.sin(wheelAngle);

            c.setStroke("#ffeb3b");
            c.setStrokeWidth(3);
            strokeLine(c, centre[0] - dx * 1.5, centre[1] - dy * 1.5, centre[0] + dx * 1.5, centre[1] + dy * 1.5);

            double power = module.getPower();
            if (Math.abs(power) > 0.001) {
                double length = power * ARROW_IN_AT_FULL_POWER;
                double tipX = centre[0] + dx * length;
                double tipY = centre[1] + dy * length;
                c.setStroke("#4caf50");
                c.setStrokeWidth(2);
                strokeLine(c, centre[0], centre[1], tipX, tipY);
                // Arrowhead.
                double back = Math.atan2(-dy * Math.signum(length), -dx * Math.signum(length));
                for (double side : new double[]{-0.5, 0.5}) {
                    strokeLine(c, tipX, tipY,
                            tipX + 1.5 * Math.cos(back + side), tipY + 1.5 * Math.sin(back + side));
                }
            }
        }

        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    // ---- Geometry (no Dashboard classes, so it can be unit-tested) -------

    /** A point given in the robot's frame (+x right, +y forward), in odometry coordinates. */
    static double[] robotToOdometry(double rx, double ry, double x, double y, double headingDeg) {
        double[] r = DriveCommand.rotate(rx, ry, Math.toRadians(headingDeg));
        return new double[]{x + r[0], y + r[1]};
    }

    /** The robot's four corners in odometry coordinates. */
    static double[][] robotOutline(double x, double y, double headingDeg, double size) {
        double h = size / 2;
        return new double[][]{
                robotToOdometry(-h, -h, x, y, headingDeg),
                robotToOdometry(h, -h, x, y, headingDeg),
                robotToOdometry(h, h, x, y, headingDeg),
                robotToOdometry(-h, h, x, y, headingDeg),
        };
    }

    /** Odometry coordinates to the field picture's. */
    static double[] toField(double x, double y) {
        double[] r = DriveCommand.rotate(x, y, Math.toRadians(MAP_ROTATION_DEG));
        return new double[]{MAP_START_X_IN + r[0], MAP_START_Y_IN + r[1]};
    }

    // ---- Drawing helpers ---------------------------------------------------

    /** An empty field: grey tiles with seams, and walls round the edge. */
    private static void drawTiles(Canvas c) {
        double h = FIELD_SIZE_IN / 2;
        c.setFill("#c8c8c8");
        c.fillRect(-h, -h, FIELD_SIZE_IN, FIELD_SIZE_IN);
        c.setStroke("#a0a0a0");
        c.setStrokeWidth(1);
        for (double v = -h + TILE_SIZE_IN; v < h - 0.01; v += TILE_SIZE_IN) {
            c.strokeLine(v, -h, v, h);
            c.strokeLine(-h, v, h, v);
        }
        c.setStroke("#424242");
        c.setStrokeWidth(3);
        c.strokePolygon(new double[]{-h, h, h, -h}, new double[]{-h, -h, h, h});
    }

    private static void strokeLine(Canvas c, double x1, double y1, double x2, double y2) {
        double[] a = toField(x1, y1);
        double[] b = toField(x2, y2);
        c.strokeLine(a[0], a[1], b[0], b[1]);
    }

    private static void strokePath(Canvas c, double[] xs, double[] ys) {
        double[] fx = new double[xs.length];
        double[] fy = new double[ys.length];
        for (int i = 0; i < xs.length; i++) {
            double[] f = toField(xs[i], ys[i]);
            fx[i] = f[0];
            fy[i] = f[1];
        }
        c.strokePolyline(fx, fy);
    }
}
