package org.firstinspires.ftc.teamcode.swerve;

import java.util.ArrayList;
import java.util.List;

/**
 * Picks out standing block towers from coloured blobs in a camera image.
 *
 * <p>Built for Into The Deep samples (red, blue and yellow, about 3.5 x 1.5 x
 * 1.5 inches). Each block of a mixed-colour tower shows up as its own blob,
 * often wider than it is tall, so a single blob says little. Instead, blobs
 * that touch or overlap are merged into groups, remembering which colours
 * each group contains. A tower is a group that's tall enough, at least as
 * tall as wide (scattered blocks make wide, flat groups), and made of at
 * least two colours (people's clothes and the pen walls are mostly one
 * colour per region).
 *
 * <p>Image coordinates in pixels: x to the right, y down. No FTC classes, so
 * it can be unit-tested on a laptop.
 */
public final class TowerFinder {

    private TowerFinder() {
    }

    /** An upright rectangle in the image, and which colours it contains. */
    public static final class Box {
        public final double x;
        public final double y;
        public final double width;
        public final double height;
        /** One bit per colour (bit 0 = the first colour detector, and so on). */
        public final int colours;

        public Box(double x, double y, double width, double height) {
            this(x, y, width, height, 0);
        }

        public Box(double x, double y, double width, double height, int colours) {
            this.x = x;
            this.y = y;
            this.width = width;
            this.height = height;
            this.colours = colours;
        }

        /** A blob found by colour detector number {@code colourIndex}. */
        public static Box ofColour(double x, double y, double width, double height, int colourIndex) {
            return new Box(x, y, width, height, 1 << colourIndex);
        }

        public int colourCount() {
            return Integer.bitCount(colours);
        }

        public double right() {
            return x + width;
        }

        public double bottom() {
            return y + height;
        }

        public double centreX() {
            return x + width / 2;
        }

        public double area() {
            return width * height;
        }

        /** True if the boxes overlap, or are within {@code gap} pixels of each other. */
        boolean near(Box o, double gap) {
            return x - gap <= o.right() && o.x - gap <= right()
                    && y - gap <= o.bottom() && o.y - gap <= bottom();
        }

        Box union(Box o) {
            double left = Math.min(x, o.x);
            double top = Math.min(y, o.y);
            return new Box(left, top, Math.max(right(), o.right()) - left,
                    Math.max(bottom(), o.bottom()) - top, colours | o.colours);
        }

        @Override
        public String toString() {
            return String.format(java.util.Locale.US, "[%.0f,%.0f %.0fx%.0f, %d colours]",
                    x, y, width, height, colourCount());
        }
    }

    /** Merges boxes that touch or overlap (within {@code gap} pixels) into groups. */
    public static List<Box> group(List<Box> boxes, double gap) {
        List<Box> groups = new ArrayList<>(boxes);
        boolean merged = true;
        while (merged) {
            merged = false;
            outer:
            for (int i = 0; i < groups.size(); i++) {
                for (int j = i + 1; j < groups.size(); j++) {
                    if (groups.get(i).near(groups.get(j), gap)) {
                        groups.set(i, groups.get(i).union(groups.get(j)));
                        groups.remove(j);
                        merged = true;
                        break outer;
                    }
                }
            }
        }
        return groups;
    }

    /**
     * The groups that look like standing towers: at least {@code minHeight}
     * pixels tall, at least {@code minTallness} times as tall as wide, and
     * containing at least {@code minColours} different colours.
     */
    public static List<Box> towers(List<Box> groups, double minHeight, double minTallness,
                                   int minColours) {
        List<Box> towers = new ArrayList<>();
        for (Box b : groups) {
            if (b.height >= minHeight && b.height >= minTallness * b.width
                    && b.colourCount() >= minColours) {
                towers.add(b);
            }
        }
        return towers;
    }

    /**
     * The tower to go for: the one whose base is lowest in the image, which
     * on a camera looking down at the floor is the closest. Null if none.
     */
    public static Box closest(List<Box> towers) {
        Box best = null;
        for (Box b : towers) {
            if (best == null || b.bottom() > best.bottom()) {
                best = b;
            }
        }
        return best;
    }

    /** All in one: blobs in, the tower to attack out (or null). */
    public static Box findTarget(List<Box> blobs, double gap, double minHeight, double minTallness,
                                 int minColours) {
        return closest(towers(group(blobs, gap), minHeight, minTallness, minColours));
    }

    /**
     * Which way the target is, in degrees relative to where the camera
     * points: positive to the left, so it adds straight onto the IMU heading
     * (counter-clockwise positive).
     */
    public static double bearingDeg(Box target, double imageWidth, double horizontalFovDeg) {
        double offset = (target.centreX() - imageWidth / 2) / (imageWidth / 2);
        return -offset * horizontalFovDeg / 2;
    }
}
