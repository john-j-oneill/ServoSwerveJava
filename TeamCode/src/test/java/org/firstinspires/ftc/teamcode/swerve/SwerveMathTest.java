package org.firstinspires.ftc.teamcode.swerve;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Laptop tests for the swerve math. Run with: ./gradlew :TeamCode:testDebugUnitTest */
public class SwerveMathTest {

    private static final double EPS = 1e-9;
    private final SwerveKinematics kinematics = new SwerveKinematics(SwerveDrive.MODULE_POSITIONS);

    @Test
    public void strafingPointsEveryModuleTheSameWay() {
        for (SwerveKinematics.ModuleState s : kinematics.toModuleStates(0, 0.5, 0)) {
            assertEquals(Math.PI / 2, s.angleRad, EPS);
            assertEquals(0.5, s.speed, EPS);
        }
    }

    @Test
    public void turningInPlacePointsModulesAlongTheCircle() {
        SwerveKinematics.ModuleState[] states = kinematics.toModuleStates(0, 0, 1);
        // Module 2 is front-right at (1, 1): counter-clockwise there is up and to the left.
        assertEquals(Math.toRadians(135), states[2].angleRad, EPS);
        for (SwerveKinematics.ModuleState s : states) {
            assertEquals(Math.sqrt(2), s.speed, EPS);
        }
    }

    @Test
    public void desaturateKeepsRatios() {
        SwerveKinematics.ModuleState[] states =
                SwerveKinematics.desaturate(kinematics.toModuleStates(1, 1, 0.5), 1.0);
        double fastest = 0;
        for (SwerveKinematics.ModuleState s : states) {
            fastest = Math.max(fastest, s.speed);
        }
        assertEquals(1.0, fastest, EPS);
    }

    @Test
    public void steeringNeverAsksForAnUnreachablePosition() {
        for (double offset : SwerveDrive.SERVO_OFFSETS) {
            for (double current = 0; current <= 1; current += 0.01) {
                for (double deg = -180; deg <= 180; deg += 1) {
                    SteeringMath.Target t = SteeringMath.choose(current, Math.toRadians(deg),
                            offset, SwerveDrive.SERVO_RANGE_PER_TURN);
                    assertTrue(t.servoPosition >= 0 && t.servoPosition <= 1);
                }
            }
        }
    }

    @Test
    public void steeringFlipsWhenThatIsCloser() {
        // Heading 0 is 0.5 turns; with offset 0 that is servo 0.54. Pointing the
        // other way is 0 turns, servo 0. From servo 0.05, flipping is closer.
        SteeringMath.Target t = SteeringMath.choose(0.05, 0, 0, 1.08);
        assertEquals(0.0, t.servoPosition, EPS);
        assertEquals(-1, t.wheelDirection, EPS);

        t = SteeringMath.choose(0.5, 0, 0, 1.08);
        assertEquals(0.54, t.servoPosition, EPS);
        assertEquals(1, t.wheelDirection, EPS);
    }

    @Test
    public void headingControllerTakesTheShortWayAndClamps() {
        assertEquals(-0.2, HeadingController.turnSpeed(170, -170, 0.01, 1), EPS);
        assertEquals(0.2, HeadingController.turnSpeed(-170, 170, 0.01, 1), EPS);
        assertEquals(0.05, HeadingController.turnSpeed(90, 0, 0.01, 0.05), EPS);
    }

    @Test
    public void calibrationRecoversKnownOffsetsAndScales() {
        double[] scales = {0.9, 1.0, 1.08, 1.3};
        for (double offset : new double[]{0.0, 0.11, 0.45, 0.55, 0.92, 0.999}) {
            for (double scale : scales) {
                double forward = SteeringMath.turnsToServo(SteeringMath.headingToTurns(Math.PI / 2), offset, scale);
                double backward = SteeringMath.turnsToServo(SteeringMath.headingToTurns(-Math.PI / 2), offset, scale);
                if (forward > 1 || backward > 1) {
                    continue; // not a position the user could line up
                }
                double[] measured = SwerveCalibration.fromMeasurements(forward, backward);
                assertEquals(scale, measured[1], 1e-9);
                // Pointing forward with the measured values lands on the same servo position, wheel forwards.
                SteeringMath.Target t = SteeringMath.choose(forward, Math.PI / 2, measured[0], measured[1]);
                assertEquals(forward, t.servoPosition, 1e-9);
                assertEquals(1, t.wheelDirection, EPS);
                // And the offset itself matches, modulo a whole turn.
                double diff = SteeringMath.wrap01(measured[0] - offset + 0.5) - 0.5;
                assertEquals(0, diff, 1e-9);
            }
        }
    }

    @Test
    public void calibrationFileRoundTrips() throws Exception {
        SwerveCalibration c = SwerveCalibration.defaults().with(2, 0.1234, 1.1111, "test")
                .withTicksPerInch(-45.678, "test");
        SwerveCalibration back = SwerveCalibration.parse(c.format(), "file");
        assertEquals(-45.678, back.ticksPerInch, 1e-3);
        for (int i = 0; i < 4; i++) {
            assertEquals(c.offsets[i], back.offsets[i], 1e-4);
            assertEquals(c.scales[i], back.scales[i], 1e-4);
        }
    }

    @Test
    public void missingValuesFallBackToDefaults() throws Exception {
        SwerveCalibration c = SwerveCalibration.parse("module1.offset=0.3\n", "file");
        assertEquals(0.3, c.offsets[1], EPS);
        assertEquals(SwerveDrive.SERVO_OFFSETS[0], c.offsets[0], EPS);
        assertEquals(SwerveDrive.SERVO_RANGE_PER_TURN, c.scales[1], EPS);
        assertEquals(SwerveDrive.TICKS_PER_INCH, c.ticksPerInch, EPS);
    }

    @Test
    public void replayAtTheRecordedHeadingGivesBackTheSameCommands() {
        Recording r = new Recording();
        double[][] commands = {{0.1, 0.0, 0.0}, {0.0, 0.3, 0.05}, {-0.2, 0.1, -0.1}};
        double[] headings = {0, 45, -120};
        for (int i = 0; i < commands.length; i++) {
            r.add(i * 0.5, new DriveCommand(commands[i][0], commands[i][1], commands[i][2]), headings[i]);
        }
        for (int i = 0; i < commands.length; i++) {
            DriveCommand c = Recording.replayCommand(r.sampleAt(i * 0.5 + 0.1), headings[i], Double.NaN, Double.NaN, new Recording.Tuning());
            assertEquals(commands[i][0], c.vx, 1e-9);
            assertEquals(commands[i][1], c.vy, 1e-9);
            assertEquals(commands[i][2], c.omega, 1e-9);
        }
    }

    @Test
    public void replayKeepsTheFieldDirectionWhenTheRobotIsTurnedAndCorrectsHeading() {
        Recording r = new Recording();
        r.add(0, new DriveCommand(0, 0.2, 0), 0); // forward, facing the start direction
        // The robot has drifted 90 degrees counter-clockwise: to keep going the
        // same way across the field it must drive to its right, and turn back clockwise.
        DriveCommand c = Recording.replayCommand(r.sampleAt(0), 90, Double.NaN, Double.NaN, new Recording.Tuning());
        assertEquals(0.2, c.vx, 1e-9);
        assertEquals(0.0, c.vy, 1e-9);
        assertEquals(-0.3, c.omega, 1e-9);
        // Errors under a degree aren't corrected.
        assertEquals(0.0, Recording.replayCommand(r.sampleAt(0), 0.5, Double.NaN, Double.NaN, new Recording.Tuning()).omega, EPS);
    }

    @Test
    public void recordingCsvRoundTripsAndLooksUpByTime() {
        Recording r = new Recording();
        r.add(0.0, new DriveCommand(0.1, 0.2, 0.03), 10);
        r.add(0.02, new DriveCommand(-0.1, 0.0, 0.0), -30);
        r.add(1.5, DriveCommand.STOP, 5);
        Recording back = Recording.fromCsv(r.toCsv());
        assertEquals(3, back.size());
        assertEquals(1.5, back.duration(), 1e-9);
        assertEquals(null, back.sampleAt(-0.1));
        assertEquals(-30, back.sampleAt(1.0).headingDeg, 1e-2);
        assertEquals(5, back.sampleAt(9).headingDeg, 1e-2);
        DriveCommand c = Recording.replayCommand(back.sampleAt(0), 10, Double.NaN, Double.NaN, new Recording.Tuning());
        assertEquals(0.1, c.vx, 1e-3);
        assertEquals(0.2, c.vy, 1e-3);
    }

    @Test
    public void servoToHeadingUndoesTheSteeringMaths() {
        for (double offset : SwerveDrive.SERVO_OFFSETS) {
            for (double deg = -179; deg < 180; deg += 7) {
                double servo = SteeringMath.turnsToServo(SteeringMath.headingToTurns(Math.toRadians(deg)), offset, 1.08);
                double back = Math.toDegrees(SteeringMath.servoToHeading(servo, offset, 1.08));
                assertEquals(0, HeadingController.wrapDegrees(back - deg), 1e-9);
            }
        }
    }

    private static double[] all(double v) {
        return new double[]{v, v, v, v};
    }

    @Test
    public void odometryAddsUpStraightMovesAndRotatesThemByHeading() {
        SwerveOdometry odo = new SwerveOdometry();
        odo.reset(all(0), 0);
        // All wheels pointing forward, rolled 100 ticks at 10 ticks per inch: 10 inches forward.
        odo.update(all(100), all(Math.PI / 2), 0, 10);
        assertEquals(0, odo.getX(), 1e-9);
        assertEquals(10, odo.getY(), 1e-9);
        // Now facing 90 degrees left: "forward" for the robot is -x on the field.
        odo.update(all(150), all(Math.PI / 2), 90, 10);
        assertEquals(-5 * Math.sin(Math.toRadians(45)) , odo.getX(), 1e-9); // rotated by the 45-degree midpoint
        odo.update(all(200), all(Math.PI / 2), 90, 10);
        assertEquals(-5 * Math.sin(Math.toRadians(45)) - 5, odo.getX(), 1e-9);
    }

    @Test
    public void odometryIgnoresTurningOnTheSpot() {
        SwerveOdometry odo = new SwerveOdometry();
        odo.reset(all(0), 0);
        SwerveKinematics.ModuleState[] states =
                new SwerveKinematics(SwerveDrive.MODULE_POSITIONS).toModuleStates(0, 0, 1);
        double[] headings = new double[4];
        for (int i = 0; i < 4; i++) {
            headings[i] = states[i].angleRad;
        }
        odo.update(all(500), headings, 30, 10);
        assertEquals(0, odo.getX(), 1e-9);
        assertEquals(0, odo.getY(), 1e-9);
    }

    @Test
    public void replayPullsTowardTheRecordedPosition() {
        Recording r = new Recording();
        r.add(0, DriveCommand.STOP, 0, 10, 0); // should be 10 inches to the right
        Recording.Tuning k = new Recording.Tuning();
        DriveCommand c = Recording.replayCommand(r.sampleAt(0), 0, 0, 0, k);
        assertEquals(Math.min(k.positionKp * 10, k.positionLimit), c.vx, 1e-9);
        assertEquals(0, c.vy, 1e-9);
        // Facing 90 degrees left, "to the field's right" is backwards for the robot.
        c = Recording.replayCommand(r.sampleAt(0), 90, 0, 0, k);
        assertEquals(0, c.vx, 1e-9);
        assertEquals(-Math.min(k.positionKp * 10, k.positionLimit), c.vy, 1e-9);
        // Close enough: no correction.
        c = Recording.replayCommand(r.sampleAt(0), 0, 9.8, 0, k);
        assertEquals(0, c.vx, 1e-9);
    }

    @Test
    public void oldRecordingsWithoutPositionsStillLoad() {
        Recording r = Recording.fromCsv("t,vx_field,vy_field,omega,heading_deg\n0.000,0.1,0.2,0.0,0.0\n");
        assertEquals(1, r.size());
        assertTrue(!r.last().hasPosition());
        Recording back = Recording.fromCsv(r.toCsv());
        assertTrue(!back.last().hasPosition());
    }

    @Test
    public void arcsSweepTheDirectionOfTravelWhileHoldingHeading() {
        // Start: straight ahead, no turning.
        DriveCommand c = DanceSwerveTeleOp.arcCommand(0, 1, 30, 30, 0.1);
        assertEquals(0, c.vx, 1e-9);
        assertEquals(0.1, c.vy, 1e-9);
        assertEquals(0, c.omega, 1e-9);
        // Two seconds into a left arc at 45 degrees a second: travelling to the robot's left.
        c = DanceSwerveTeleOp.arcCommand(2, 1, 30, 30, 0.1);
        assertEquals(-0.1, c.vx, 1e-9);
        assertEquals(0, c.vy, 1e-9);
        // A right arc goes the other way.
        c = DanceSwerveTeleOp.arcCommand(2, -1, 30, 30, 0.1);
        assertEquals(0.1, c.vx, 1e-9);
        // If the robot has turned 10 degrees left, the travel direction stays put
        // on the field (so it shifts in the robot frame) and it turns back.
        c = DanceSwerveTeleOp.arcCommand(0, 1, 30, 40, 0.1);
        assertEquals(0.1 * Math.cos(Math.toRadians(80)), c.vx, 1e-9);
        assertTrue(c.omega < 0);
    }

    @Test
    public void mapDrawsTheRobotWhereOdometrySaysAndRotatedByHeading() {
        // Facing 90 degrees left at (10, 20): the robot's front-right corner
        // (+7, +7 in its own frame) is at (10 - 7, 20 + 7).
        double[][] outline = DashboardMap.robotOutline(10, 20, 90, 14);
        assertEquals(3, outline[2][0], 1e-9);
        assertEquals(27, outline[2][1], 1e-9);
        // With the default map settings, odometry coordinates are field coordinates.
        double[] f = DashboardMap.toField(5, -3);
        assertEquals(5, f[0], 1e-9);
        assertEquals(-3, f[1], 1e-9);
    }

    @Test
    public void selfTestReturnsToTheStart() {
        // 20 inches ahead of the start, facing the start direction: back up at full return speed.
        DriveCommand c = SwerveSelfTest.returnToStart(0, 20, 0);
        assertEquals(0, c.vx, 1e-9);
        assertEquals(-SwerveSelfTest.RETURN_SPEED, c.vy, 1e-9);
        // Turned 90 degrees left (facing the field's -x), 20 inches right of the start:
        // the start is straight ahead, and it turns back clockwise.
        c = SwerveSelfTest.returnToStart(20, 0, 90);
        assertEquals(0, c.vx, 1e-9);
        assertEquals(SwerveSelfTest.RETURN_SPEED, c.vy, 1e-9);
        assertTrue(c.omega < 0);
        // Close enough: stop.
        assertEquals(DriveCommand.STOP, SwerveSelfTest.returnToStart(0.2, 0, 1));
    }
}
