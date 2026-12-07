package org.firstinspires.ftc.teamcode.swerve;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Laptop tests for Tower Hunter's patrol. */
public class TowerHunterTest {

    @Test
    public void patrolDrivesAlongTheFieldWhileLookingThatWay() {
        // At the start of a sweep (t = 0) it looks straight along the direction
        // of travel. Travelling to the field's +x (0 degrees) means facing heading -90.
        DriveCommand c = TowerHunter.patrolCommand(0, 0, -90, 0.1);
        // Facing -90, the field's +x is straight ahead for the robot.
        assertEquals(0, c.vx, 1e-9);
        assertEquals(0.1, c.vy, 1e-9);
        assertEquals(0, c.omega, 1e-9);
    }

    @Test
    public void patrolCrabWalksWhenLookingAway() {
        // Mid-sweep the eyes are turned away from the direction of travel, but
        // the robot still drives along the field's +y: sideways for the robot.
        DriveCommand c = TowerHunter.patrolCommand(90, 0, 90, 0.1);
        assertEquals(0.1, c.vx, 1e-9);
        assertEquals(0, c.vy, 1e-9);
        // And it turns back toward looking along +y (heading 0): clockwise.
        assertTrue(c.omega < 0);
    }

    @Test
    public void bounceTurnsBackOnlyWhenOutsideAndHeadingOut() {
        double r = 24;
        // Inside the pen: carry on.
        assertSameDirection(0, TowerHunter.bounce(10, 0, 0, r, 15));
        // Outside to the right and heading further right: turn back toward the middle (180), plus spread.
        assertSameDirection(195, TowerHunter.bounce(30, 0, 0, r, 15));
        // Outside but already heading back in: carry on.
        assertSameDirection(170, TowerHunter.bounce(30, 0, 170, r, 15));
    }

    /** 195 and -165 degrees are the same direction. */
    private static void assertSameDirection(double expectedDeg, double actualDeg) {
        assertEquals(0, HeadingController.wrapDegrees(actualDeg - expectedDeg), 1e-9);
    }
}
