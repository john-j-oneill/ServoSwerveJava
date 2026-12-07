package org.firstinspires.ftc.teamcode.swerve;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.Locale;

/**
 * Plays back a drive recorded with Record Auto. Choose the slot with the
 * D-pad during init, on either gamepad.
 *
 * <p>Follows the recorded velocities, corrected toward the recorded position
 * (from odometry) and heading (from the IMU). When the recording ends it keeps
 * correcting for up to SETTLE_SECONDS so the robot finishes on the right spot.
 */
@Config("Swerve Replay")
@Autonomous(name = "Replay Auto", group = "Swerve", preselectTeleOp = "FullSwerve (Java)")
public class ReplayAuto extends LinearOpMode {

    public static double SETTLE_SECONDS = 1.5;
    /** Settling ends early once the heading is this close. */
    public static double SETTLED_HEADING_DEG = 2.0;
    /** How hard replay corrects toward the recorded position and heading. */
    public static Recording.Tuning TUNING = new Recording.Tuning();

    @Override
    public void runOpMode() {
        telemetry = Dashboard.wrap(telemetry);
        SwerveDrive swerve = new SwerveDrive(hardwareMap);
        DashboardMap map = new DashboardMap(swerve);
        IMU imu = SwerveDrive.initImu(hardwareMap);

        int slot = 1;
        Recording recording = AutoStorage.load(slot);
        String slotInfo = AutoStorage.describe(slot, recording);
        map.setRecordedPath(recording);
        while (opModeInInit()) {
            boolean up = gamepad1.dpadUpWasPressed() | gamepad2.dpadUpWasPressed();
            boolean down = gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed();
            if (up || down) {
                slot = AutoStorage.step(slot, up ? 1 : -1);
                recording = AutoStorage.load(slot);
                slotInfo = AutoStorage.describe(slot, recording);
                map.setRecordedPath(recording);
            }
            // Show the robot at the start of the recorded path.
            double initHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            swerve.updateOdometry(initHeading);
            map.update(initHeading);
            telemetry.addLine("REPLAY AUTO");
            telemetry.addLine();
            telemetry.addLine("D-pad up / down: choose a slot");
            telemetry.addLine(">> " + slotInfo);
            telemetry.addLine();
            telemetry.addLine("Put the robot exactly where the recording started, "
                    + "facing the same way, then press START.");
            telemetry.update();
        }

        if (recording == null || recording.size() == 0) {
            while (opModeIsActive()) {
                telemetry.addLine("Nothing to replay in slot " + slot + ". Record one with Record Auto.");
                telemetry.update();
            }
            return;
        }

        boolean tracksPosition = recording.last().hasPosition();
        imu.resetYaw();
        swerve.resetOdometry(0);
        map.clearTrail();
        ElapsedTime clock = new ElapsedTime();
        while (opModeIsActive()) {
            double t = clock.seconds();
            double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            swerve.updateOdometry(headingDeg);
            Recording.Sample sample = recording.sampleAt(t);
            if (sample == null) {
                continue;
            }
            double x = swerve.getX();
            double y = swerve.getY();
            double positionError = Recording.positionError(sample, x, y);
            double headingError = Math.abs(HeadingController.wrapDegrees(sample.headingDeg - headingDeg));

            boolean settling = t > recording.duration();
            if (settling && (t > recording.duration() + SETTLE_SECONDS
                    || (positionError < TUNING.positionDeadbandIn && headingError < SETTLED_HEADING_DEG))) {
                break;
            }
            swerve.drive(Recording.replayCommand(sample, headingDeg, x, y, TUNING));
            map.update(headingDeg);

            telemetry.addLine(String.format(Locale.US, "REPLAYING slot %d:  %.1f / %.1f s%s",
                    slot, Math.min(t, recording.duration()), recording.duration(),
                    settling ? "  (settling)" : ""));
            telemetry.addData("Heading", "%.1f  (recorded %.1f)", headingDeg, sample.headingDeg);
            if (tracksPosition) {
                telemetry.addData("Position", "x %.1f, y %.1f  (recorded %.1f, %.1f)",
                        x, y, sample.x, sample.y);
                telemetry.addData("Off by", "%.1f in", positionError);
            } else {
                telemetry.addLine("This recording has no positions: heading correction only.");
            }
            telemetry.update();
        }
        swerve.stop();

        while (opModeIsActive()) {
            telemetry.addLine("Replay of slot " + slot + " finished.");
            telemetry.addData("Ended at", "x %.1f, y %.1f in, heading %.1f",
                    swerve.getX(), swerve.getY(),
                    imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
            if (tracksPosition) {
                Recording.Sample end = recording.last();
                telemetry.addData("Recorded end", "x %.1f, y %.1f in, heading %.1f",
                        end.x, end.y, end.headingDeg);
            }
            telemetry.update();
        }
    }
}
