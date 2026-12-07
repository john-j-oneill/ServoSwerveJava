package org.firstinspires.ftc.teamcode.swerve;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * Picks out standing block towers from coloured blobs in a camera image.
 *
 * <p>Built for Into The Deep samples (red, blue and yellow, about 3.5 x 1.5 x
 * 1.5 inches). Blocks of one colour that touch merge into a single blob, so
 * the camera can't count them; but every change of colour going up a stack
 * is visible. So blobs stacked on top of each other (touching vertically, and
 * overlapping side to side) are merged into groups, each remembering its
 * member blobs. Blobs merely side by side, like knocked-down samples lying
 * next to a tower's base, stay separate. A tower is a group that is:
 * <ul>
 *   <li>tall enough, and at least as tall as its widest block (two flat
 *       samples stacked are still wider than tall), and</li>
 *   <li>made of at least {@code minBands} colour bands going up, for example
 *       red-blue-red. A red shirt over blue jeans is only 2 bands, and the pen
 *       walls are 1.</li>
 * </ul>
 *
 * <p>Image coordinates in pixels: x to the right, y down. No FTC classes, so
 * it can be unit-tested on a laptop.
 */
public final class TowerFinder {

    private TowerFinder() {
    }

    /**
     * An upright rectangle in the image. A single blob has one colour; a group
     * of touching blobs keeps the blobs it was made from.
     */
    public static final class Box {
        public final double x;
        public final double y;
        public final double width;
        public final double height;
        /** Which colour detector found it (0, 1, 2...), or -1 for a group or unknown. */
        public final int colour;
        /** The blobs a group is made of; just this box for a single blob. */
        public final List<Box> members;

        public Box(double x, double y, double width, double height) {
            this(x, y, width, height, -1);
        }

        private Box(double x, double y, double width, double height, int colour) {
            this.x = x;
            this.y = y;
            this.width = width;
            this.height = height;
            this.colour = colour;
            this.members = Collections.singletonList(this);
        }

        private Box(double x, double y, double width, double height, List<Box> members) {
            this.x = x;
            this.y = y;
            this.width = width;
            this.height = height;
            this.colour = -1;
            this.members = Collections.unmodifiableList(members);
        }

        /** A blob found by colour detector number {@code colourIndex}. */
        public static Box ofColour(double x, double y, double width, double height, int colourIndex) {
            return new Box(x, y, width, height, colourIndex);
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

        public double centreY() {
            return y + height / 2;
        }

        public double area() {
            return width * height;
        }

        /**
         * The width of the widest single blob in the box. Used for "taller
         * than wide", so a tower stacked slightly crooked isn't judged by its
         * overall, wider outline.
         */
        public double widestMember() {
            double widest = 0;
            for (Box m : members) {
                widest = Math.max(widest, m.width);
            }
            return widest;
        }

        /**
         * How many colour bands the box has going up: its member blobs sorted
         * by height in the image, counting each change of colour. Red-blue-red
         * is 3; red-red-blue is 2 (and the two reds would have merged into one
         * blob anyway).
         */
        public int bands() {
            List<Box> sorted = new ArrayList<>(members);
            Collections.sort(sorted, new Comparator<Box>() {
                @Override
                public int compare(Box a, Box b) {
                    return Double.compare(a.centreY(), b.centreY());
                }
            });
            int bands = 0;
            int previous = Integer.MIN_VALUE;
            for (Box b : sorted) {
                if (b.colour != previous) {
                    bands++;
                    previous = b.colour;
                }
            }
            return bands;
        }

        /**
         * True if one box sits on the other: within {@code gap} pixels
         * vertically, and overlapping side to side by at least half the
         * narrower box's width.
         */
        boolean stackedWith(Box o, double gap) {
            boolean verticallyNear = y - gap <= o.bottom() && o.y - gap <= bottom();
            double overlap = Math.min(right(), o.right()) - Math.max(x, o.x);
            return verticallyNear && overlap >= 0.5 * Math.min(width, o.width);
        }

        Box union(Box o) {
            double left = Math.min(x, o.x);
            double top = Math.min(y, o.y);
            List<Box> all = new ArrayList<>(members);
            all.addAll(o.members);
            return new Box(left, top, Math.max(right(), o.right()) - left,
                    Math.max(bottom(), o.bottom()) - top, all);
        }

        @Override
        public String toString() {
            return String.format(java.util.Locale.US, "[%.0f,%.0f %.0fx%.0f, %d bands]",
                    x, y, width, height, bands());
        }
    }

    /** Merges boxes stacked on each other (within {@code gap} pixels vertically) into groups. */
    public static List<Box> group(List<Box> boxes, double gap) {
        List<Box> groups = new ArrayList<>(boxes);
        boolean merged = true;
        while (merged) {
            merged = false;
            outer:
            for (int i = 0; i < groups.size(); i++) {
                for (int j = i + 1; j < groups.size(); j++) {
                    if (groups.get(i).stackedWith(groups.get(j), gap)) {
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
     * with at least {@code minBands} colour bands going up.
     */
    public static List<Box> towers(List<Box> groups, double minHeight, double minTallness,
                                   int minBands) {
        List<Box> towers = new ArrayList<>();
        for (Box b : groups) {
            if (rejectReason(b, minHeight, minTallness, minBands) == null) {
                towers.add(b);
            }
        }
        return towers;
    }

    /**
     * Why a group isn't a tower, in a few words for the camera view ("2 bands",
     * "too flat", "too short"), or null if it is one.
     */
    public static String rejectReason(Box group, double minHeight, double minTallness, int minBands) {
        if (group.height < minHeight) {
            return "too short";
        }
        if (group.height < minTallness * group.widestMember()) {
            return "too flat";
        }
        int bands = group.bands();
        if (bands < minBands) {
            return bands == 1 ? "1 band" : bands + " bands";
        }
        return null;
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
                                 int minBands) {
        return closest(towers(group(blobs, gap), minHeight, minTallness, minBands));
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
