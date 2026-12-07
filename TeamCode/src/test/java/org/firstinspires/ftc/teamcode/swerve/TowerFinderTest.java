package org.firstinspires.ftc.teamcode.swerve;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.swerve.TowerFinder.Box;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;

/** Laptop tests for telling towers of Into The Deep samples from scattered ones. */
public class TowerFinderTest {

    private static final double GAP = 6;
    private static final double MIN_HEIGHT = 25;
    private static final double TALLNESS = 1.0;
    private static final int MIN_COLOURS = 2;
    private static final int RED = 0;
    private static final int BLUE = 1;
    private static final int YELLOW = 2;

    /** A sample lying flat, seen from the side: about 3.5 x 1.5, so 35 x 15 pixels. */
    private static Box flat(double x, double y, int colour) {
        return Box.ofColour(x, y, 35, 15, colour);
    }

    private static Box find(List<Box> blobs) {
        return TowerFinder.findTarget(blobs, GAP, MIN_HEIGHT, TALLNESS, MIN_COLOURS);
    }

    @Test
    public void threeFlatSamplesOfMixedColoursAreATower() {
        List<Box> blobs = Arrays.asList(flat(100, 100, RED), flat(101, 115, BLUE), flat(99, 130, YELLOW));
        Box target = find(blobs);
        assertNotNull(target);
        assertEquals(100, target.y, 1e-9);
        assertEquals(145, target.bottom(), 1e-9);
        assertEquals(3, target.colourCount());
    }

    @Test
    public void twoSamplesStoodUpright() {
        // Stood on end, each sample is tall and thin.
        List<Box> blobs = Arrays.asList(Box.ofColour(100, 60, 15, 35, RED), Box.ofColour(100, 95, 15, 35, YELLOW));
        assertNotNull(find(blobs));
    }

    @Test
    public void aSingleColourIsNotATower() {
        // Could be a tower of red samples, but could just as well be a red shirt or leg.
        Box tallRed = Box.ofColour(100, 50, 30, 90, RED);
        assertNull(find(Arrays.asList(tallRed)));
        // Unless the colour rule is turned down to 1.
        assertNotNull(TowerFinder.findTarget(Arrays.asList(tallRed), GAP, MIN_HEIGHT, TALLNESS, 1));
    }

    @Test
    public void scatteredSamplesAreNotATower() {
        List<Box> apart = Arrays.asList(flat(10, 200, RED), flat(120, 210, BLUE), flat(240, 190, YELLOW));
        assertNull(find(apart));
        // Samples lying side by side touch and mix colours, but make a wide, flat group.
        List<Box> row = Arrays.asList(flat(100, 200, RED), flat(135, 200, BLUE), flat(170, 202, YELLOW));
        assertNull(find(row));
        // Two flat samples on top of each other are wider than tall, so not yet a tower.
        assertNull(find(Arrays.asList(flat(100, 100, RED), flat(100, 115, BLUE))));
    }

    @Test
    public void goesForTheClosestTower() {
        // Two towers; the second stands lower in the image, so it's nearer.
        List<Box> blobs = Arrays.asList(
                flat(20, 40, RED), flat(20, 55, BLUE), flat(20, 70, YELLOW),
                flat(200, 120, BLUE), flat(200, 135, YELLOW), flat(200, 150, RED));
        assertEquals(200, find(blobs).x, 1e-9);
    }

    @Test
    public void groupingJoinsChainsOfTouchingBlobsAndTheirColours() {
        // A touches B, B touches C, but A doesn't touch C: all one group, all three colours.
        List<Box> groups = TowerFinder.group(Arrays.asList(
                Box.ofColour(0, 0, 10, 10, RED), Box.ofColour(0, 12, 10, 10, BLUE),
                Box.ofColour(0, 24, 10, 10, YELLOW)), GAP);
        assertEquals(1, groups.size());
        assertEquals(34, groups.get(0).height, 1e-9);
        assertEquals(3, groups.get(0).colourCount());
    }

    @Test
    public void bearingIsPositiveToTheLeft() {
        // Image 320 wide, 60 degree view: a tower at the left edge is 30 degrees left.
        assertEquals(30, TowerFinder.bearingDeg(new Box(-10, 0, 20, 50), 320, 60), 1e-9);
        assertEquals(0, TowerFinder.bearingDeg(new Box(150, 0, 20, 50), 320, 60), 1e-9);
        assertTrue(TowerFinder.bearingDeg(new Box(300, 0, 20, 50), 320, 60) < 0);
    }
}
