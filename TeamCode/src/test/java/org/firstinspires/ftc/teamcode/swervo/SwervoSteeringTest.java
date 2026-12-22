package org.firstinspires.ftc.teamcode.swervo;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/** Laptop tests for the Swervo steering math. Run with: ./gradlew :TeamCode:testDebugUnitTest */
public class SwervoSteeringTest {

    private static final double EPS = 1e-9;

    @Test
    public void voltageMapsToOneTurn() {
        assertEquals(0, SwervoSteering.sensorDegrees(0, 3.3), EPS);
        assertEquals(90, SwervoSteering.sensorDegrees(0.825, 3.3), EPS);
        assertEquals(180, SwervoSteering.sensorDegrees(1.65, 3.3), EPS);
        assertEquals(0, SwervoSteering.sensorDegrees(3.3, 3.3), EPS);   // full scale is a whole turn
    }

    @Test
    public void wrappingStaysInRange() {
        assertEquals(180, SwervoSteering.wrap180(-180), EPS);
        assertEquals(-170, SwervoSteering.wrap180(190), EPS);
        assertEquals(10, SwervoSteering.wrap180(370), EPS);
        assertEquals(350, SwervoSteering.wrap360(-10), EPS);
    }

    @Test
    public void zeroAndSignGiveTheWheelAngle() {
        assertEquals(0, SwervoSteering.wheelDegrees(123, 123, 1), EPS);
        assertEquals(10, SwervoSteering.wheelDegrees(133, 123, 1), EPS);
        assertEquals(-10, SwervoSteering.wheelDegrees(133, 123, -1), EPS);
        // across the sensor's wrap
        assertEquals(20, SwervoSteering.wheelDegrees(5, 345, 1), EPS);
    }

    @Test
    public void turnsTheShortWayRound() {
        SwervoSteering.Plan p = SwervoSteering.plan(170, -170, false);
        assertEquals(20, p.errorDeg, EPS);
        assertEquals(1, p.driveSign);
    }

    @Test
    public void flipsRatherThanTurnMoreThanAQuarter() {
        SwervoSteering.Plan p = SwervoSteering.plan(0, 120, true);
        assertEquals(-60, p.errorDeg, EPS);
        assertEquals(-1, p.driveSign);
        SwervoSteering.Plan q = SwervoSteering.plan(0, 120, false);
        assertEquals(120, q.errorDeg, EPS);
        assertEquals(1, q.driveSign);
        SwervoSteering.Plan r = SwervoSteering.plan(0, 80, true);
        assertEquals(80, r.errorDeg, EPS);
        assertEquals(1, r.driveSign);
    }

    @Test
    public void servoPowerHasAFloorACeilingAndADeadband() {
        assertEquals(0, SwervoSteering.servoPower(1.5, 0.01, 0.08, 0.6, 2), EPS);
        assertEquals(0.08, SwervoSteering.servoPower(3, 0.01, 0.08, 0.6, 2), EPS);
        assertEquals(-0.3, SwervoSteering.servoPower(-30, 0.01, 0.08, 0.6, 2), EPS);
        assertEquals(0.6, SwervoSteering.servoPower(170, 0.01, 0.08, 0.6, 2), EPS);
    }

    @Test
    public void dampingBrakesAsItNearsTheTarget() {
        // 30 deg to go, still: pushes like plain P
        assertEquals(0.18, SwervoSteering.pdPower(30, 0, 0.006, 0.0006, 0.08, 0.6, 2), EPS);
        // 30 deg to go but already turning toward it at 200 deg/s: pushes less (0.06, lifted to the floor)
        assertEquals(0.08, SwervoSteering.pdPower(30, 200, 0.006, 0.0006, 0.08, 0.6, 2), EPS);
        // 10 deg to go at 200 deg/s: brakes (no floor when braking)
        assertEquals(-0.06, SwervoSteering.pdPower(10, 200, 0.006, 0.0006, 0.08, 0.6, 2), EPS);
        assertEquals(-0.162, SwervoSteering.pdPower(3, 300, 0.006, 0.0006, 0.08, 0.6, 2), EPS);
        // the floor pushing toward the target, and nothing inside the deadband
        assertEquals(0.08, SwervoSteering.pdPower(5, 0, 0.006, 0.0006, 0.08, 0.6, 2), EPS);
        assertEquals(0, SwervoSteering.pdPower(1, 300, 0.006, 0.0006, 0.08, 0.6, 2), EPS);
    }

    @Test
    public void rateUsesTheShortWayAcrossTheWrap() {
        assertEquals(20, SwervoSteering.delta(170, -170), EPS);
    }
}
