package org.firstinspires.ftc.teamcode.swerve;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.swerve.TowerFinder.Box;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;

/** Laptop tests for telling towers from scattered blocks. */
public class TowerFinderTest {

    private static final double GAP = 6;
    private static final double MIN_HEIGHT = 25;
    private static final double TALLNESS = 1.3;

    /** A brick seen from the side: wider than it is tall, like a Duplo brick. */
    private static Box brick(double x, double y) {
        return new Box(x, y, 40, 20);
    }

    @Test
    public void bricksStackedInAColumnAreOneTower() {
        // Three differently coloured bricks, one on top of the other: each is
        // its own blob, and each is wider than tall.
        List<Box> blobs = Arrays.asList(brick(100, 100), brick(100, 120), brick(102, 140));
        Box target = TowerFinder.findTarget(blobs, GAP, MIN_HEIGHT, TALLNESS);
        assertNotNull(target);
        assertEquals(100, target.y, 1e-9);
        assertEquals(160, target.bottom(), 1e-9);
    }

    @Test
    public void scatteredBricksAreNotATower() {
        List<Box> apart = Arrays.asList(brick(10, 200), brick(120, 210), brick(240, 190));
        assertNull(TowerFinder.findTarget(apart, GAP, MIN_HEIGHT, TALLNESS));
        // Bricks lying side by side touch, but make a wide, flat group.
        List<Box> row = Arrays.asList(brick(100, 200), brick(140, 200), brick(180, 202));
        assertNull(TowerFinder.findTarget(row, GAP, MIN_HEIGHT, TALLNESS));
    }

    @Test
    public void goesForTheClosestTower() {
        // Two towers; the second stands lower in the image, so it's nearer.
        List<Box> blobs = Arrays.asList(
                brick(20, 40), brick(20, 60), brick(20, 80),
                brick(200, 120), brick(200, 140), brick(200, 160));
        Box target = TowerFinder.findTarget(blobs, GAP, MIN_HEIGHT, TALLNESS);
        assertEquals(200, target.x, 1e-9);
    }

    @Test
    public void aSingleBrickIsTooShort() {
        assertNull(TowerFinder.findTarget(Arrays.asList(new Box(0, 0, 10, 20)),
                GAP, MIN_HEIGHT, TALLNESS));
    }

    @Test
    public void groupingJoinsChainsOfTouchingBlobs() {
        // A touches B, B touches C, but A doesn't touch C: all one group.
        List<Box> groups = TowerFinder.group(Arrays.asList(
                new Box(0, 0, 10, 10), new Box(0, 12, 10, 10), new Box(0, 24, 10, 10)), GAP);
        assertEquals(1, groups.size());
        assertEquals(34, groups.get(0).height, 1e-9);
    }

    @Test
    public void bearingIsPositiveToTheLeft() {
        // Image 320 wide, 60 degree view: a tower at the left edge is 30 degrees left.
        assertEquals(30, TowerFinder.bearingDeg(new Box(-10, 0, 20, 50), 320, 60), 1e-9);
        assertEquals(0, TowerFinder.bearingDeg(new Box(150, 0, 20, 50), 320, 60), 1e-9);
        assertTrue(TowerFinder.bearingDeg(new Box(300, 0, 20, 50), 320, 60) < 0);
    }
}
