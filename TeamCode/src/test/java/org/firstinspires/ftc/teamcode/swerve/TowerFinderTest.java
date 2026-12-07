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
    private static final int MIN_BANDS = 3;
    private static final int RED = 0;
    private static final int BLUE = 1;
    private static final int YELLOW = 2;

    /** A sample lying flat, seen from the side: about 3.5 x 1.5, so 35 x 15 pixels. */
    private static Box flat(double x, double y, int colour) {
        return Box.ofColour(x, y, 35, 15, colour);
    }

    private static Box find(List<Box> blobs) {
        return TowerFinder.findTarget(blobs, GAP, MIN_HEIGHT, TALLNESS, MIN_BANDS);
    }

    @Test
    public void threeFlatSamplesOfMixedColoursAreATower() {
        List<Box> blobs = Arrays.asList(flat(100, 100, RED), flat(101, 115, BLUE), flat(99, 130, YELLOW));
        Box target = find(blobs);
        assertNotNull(target);
        assertEquals(100, target.y, 1e-9);
        assertEquals(145, target.bottom(), 1e-9);
        assertEquals(3, target.bands());
    }

    @Test
    public void twoColoursAlternatingMakeThreeBands() {
        // Red-blue-red is 3 bands from only 2 colours.
        List<Box> blobs = Arrays.asList(flat(100, 100, RED), flat(100, 115, BLUE), flat(100, 130, RED));
        Box target = find(blobs);
        assertNotNull(target);
        assertEquals(3, target.bands());
    }

    @Test
    public void anEightBlockTowerStoodOnEnd() {
        // Stood on end, each sample is tall and thin; the Girl Scouts managed eight.
        int[] colours = {RED, BLUE, YELLOW, RED, BLUE, YELLOW, RED, BLUE};
        Box[] blobs = new Box[colours.length];
        for (int i = 0; i < colours.length; i++) {
            blobs[i] = Box.ofColour(150, 10 + i * 25, 10, 25, colours[i]);
        }
        Box target = find(Arrays.asList(blobs));
        assertNotNull(target);
        assertEquals(8, target.bands());
    }

    @Test
    public void shirtAndJeansAreNotATower() {
        // Red over blue, tall and thin: two bands, not three.
        List<Box> person = Arrays.asList(Box.ofColour(100, 0, 40, 60, RED), Box.ofColour(105, 60, 30, 80, BLUE));
        assertNull(find(person));
    }

    @Test
    public void sameColoursTouchingCountAsOneBand() {
        // Red-red-blue: the two reds would merge into one blob anyway, so 2 bands.
        List<Box> blobs = Arrays.asList(flat(100, 100, RED), flat(100, 115, RED), flat(100, 130, BLUE));
        assertNull(find(blobs));
    }

    @Test
    public void aSingleColourIsNotATower() {
        // Could be a tower of red samples, but could just as well be a red leg.
        Box tallRed = Box.ofColour(100, 50, 30, 90, RED);
        assertNull(find(Arrays.asList(tallRed)));
        // Unless the band rule is turned down to 1.
        assertNotNull(TowerFinder.findTarget(Arrays.asList(tallRed), GAP, MIN_HEIGHT, TALLNESS, 1));
    }

    @Test
    public void scatteredSamplesAreNotATower() {
        List<Box> apart = Arrays.asList(flat(10, 200, RED), flat(120, 210, BLUE), flat(240, 190, YELLOW));
        assertNull(find(apart));
        // Samples lying side by side touch and mix colours, but make a wide, flat group.
        List<Box> row = Arrays.asList(flat(100, 200, RED), flat(135, 200, BLUE), flat(170, 202, YELLOW));
        assertNull(find(row));
        // Two flat samples on top of each other: wider than tall, and only 2 bands.
        assertNull(find(Arrays.asList(flat(100, 100, RED), flat(100, 115, BLUE))));
    }

    @Test
    public void knockedDownSamplesBesideATowerDontSpoilIt() {
        // A red-blue-yellow tower with two fallen samples lying against its base.
        List<Box> blobs = Arrays.asList(
                flat(100, 100, RED), flat(100, 115, BLUE), flat(100, 130, YELLOW),
                flat(30, 132, YELLOW), flat(65, 131, RED), flat(136, 132, BLUE));
        Box target = find(blobs);
        assertNotNull(target);
        assertEquals(100, target.x, 1e-9);
        assertEquals(35, target.width, 1e-9);
    }

    @Test
    public void slightlyOffsetStacksStillCount() {
        // Kids don't stack perfectly: each sample shifted a little.
        List<Box> blobs = Arrays.asList(flat(100, 100, RED), flat(110, 115, BLUE), flat(95, 130, YELLOW));
        assertNotNull(find(blobs));
    }

    @Test
    public void rejectReasonsExplainWhy() {
        assertEquals("too short", TowerFinder.rejectReason(flat(0, 0, RED), MIN_HEIGHT, TALLNESS, MIN_BANDS));
        assertEquals("too flat", TowerFinder.rejectReason(
                Box.ofColour(0, 0, 100, 40, RED), MIN_HEIGHT, TALLNESS, MIN_BANDS));
        Box twoBands = TowerFinder.group(Arrays.asList(
                Box.ofColour(0, 0, 20, 30, RED), Box.ofColour(0, 30, 20, 30, BLUE)), GAP).get(0);
        assertEquals("2 bands", TowerFinder.rejectReason(twoBands, MIN_HEIGHT, TALLNESS, MIN_BANDS));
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
    public void groupingJoinsChainsOfTouchingBlobs() {
        // A touches B, B touches C, but A doesn't touch C: all one group, three bands.
        List<Box> groups = TowerFinder.group(Arrays.asList(
                Box.ofColour(0, 0, 10, 10, RED), Box.ofColour(0, 12, 10, 10, BLUE),
                Box.ofColour(0, 24, 10, 10, YELLOW)), GAP);
        assertEquals(1, groups.size());
        assertEquals(34, groups.get(0).height, 1e-9);
        assertEquals(3, groups.get(0).bands());
        assertEquals(3, groups.get(0).members.size());
    }

    @Test
    public void bearingIsPositiveToTheLeft() {
        // Image 320 wide, 60 degree view: a tower at the left edge is 30 degrees left.
        assertEquals(30, TowerFinder.bearingDeg(new Box(-10, 0, 20, 50), 320, 60), 1e-9);
        assertEquals(0, TowerFinder.bearingDeg(new Box(150, 0, 20, 50), 320, 60), 1e-9);
        assertTrue(TowerFinder.bearingDeg(new Box(300, 0, 20, 50), 320, 60) < 0);
    }
}
