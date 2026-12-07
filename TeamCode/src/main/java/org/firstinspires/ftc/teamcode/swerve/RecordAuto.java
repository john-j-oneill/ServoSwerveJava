package org.firstinspires.ftc.teamcode.swerve;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.io.IOException;
import java.util.Locale;

/**
 * Record an autonomous by driving it. Drive with gamepad 2, exactly as in
 * the TeleOp; the menu buttons work on either gamepad. Recordings are saved
 * in numbered slots (see AutoStorage) and played back by Replay Auto.
 */
@Config("Swerve Record")
@TeleOp(name = "Record Auto", group = "Swerve")
public class RecordAuto extends LinearOpMode {

    /** The length of the FTC autonomous period. */
    public static double MAX_SECONDS = 30;

    private enum State { SETUP, ARMED, RECORDING, REVIEW }

    private State state = State.SETUP;
    private int slot = 1;
    private Recording recording;
    private String message = "";
    /** What's in the chosen slot; refreshed only when it can change. */
    private String slotInfo = "";

    @Override
    public void runOpMode() {
        telemetry = Dashboard.wrap(telemetry);
        SwerveDrive swerve = new SwerveDrive(hardwareMap);
        DashboardMap map = new DashboardMap(swerve);
        IMU imu = SwerveDrive.initImu(hardwareMap);
        TeleOpDriver driver = new TeleOpDriver();
        ElapsedTime clock = new ElapsedTime();
        slotInfo = AutoStorage.describe(slot);

        telemetry.addLine("RECORD AUTO");
        telemetry.addLine();
        telemetry.addLine("Drive the robot as in TeleOp (gamepad 2) and this records it, "
                + "so Replay Auto can play it back.");
        telemetry.addLine();
        telemetry.addLine("Press START (play) to begin.");
        telemetry.update();
        waitForStart();
        swerve.resetOdometry(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));

        while (opModeIsActive()) {
            boolean a = gamepad1.aWasPressed() | gamepad2.aWasPressed();
            boolean b = gamepad1.bWasPressed() | gamepad2.bWasPressed();
            boolean up = gamepad1.dpadUpWasPressed() | gamepad2.dpadUpWasPressed();
            boolean down = gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed();
            double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            swerve.updateOdometry(headingDeg);

            switch (state) {
                case SETUP: {
                    swerve.drive(driver.update(gamepad2, headingDeg));
                    if (up || down) changeSlot(up ? 1 : -1);

                    telemetry.addLine("RECORD AUTO: GET READY");
                    telemetry.addLine();
                    telemetry.addLine("Drive or carry the robot to where the auto will start, "
                            + "facing the way it will start. Remember this spot: "
                            + "replays have to start from exactly here.");
                    telemetry.addLine();
                    telemetry.addLine("D-pad up / down: choose a slot");
                    telemetry.addLine(">> " + slotInfo);
                    telemetry.addLine();
                    telemetry.addLine("A: ready, start recording");
                    if (!message.isEmpty()) {
                        telemetry.addLine();
                        telemetry.addLine(message);
                    }

                    if (a) {
                        swerve.stop();
                        imu.resetYaw();
                        swerve.resetOdometry(0);
                        map.clearTrail();
                        map.setRecordedPath(null);
                        driver.setTargetHeading(0);
                        message = "";
                        state = State.ARMED;
                    }
                    break;
                }
                case ARMED: {
                    swerve.stop();
                    telemetry.addLine("RECORD AUTO: ARMED (slot " + slot + ")");
                    telemetry.addLine();
                    telemetry.addLine("Recording starts the moment you move a stick, "
                            + "and runs for up to 30 seconds.");
                    telemetry.addLine();
                    telemetry.addLine("Pauses after that are recorded too, so you can "
                            + "wait for things like other robots.");
                    telemetry.addLine();
                    telemetry.addLine("B: cancel");

                    if (TeleOpDriver.sticksMoved(gamepad2)) {
                        recording = new Recording();
                        clock.reset();
                        state = State.RECORDING;
                    } else if (b) {
                        state = State.SETUP;
                    }
                    break;
                }
                case RECORDING: {
                    double t = clock.seconds();
                    if (t >= MAX_SECONDS || b) {
                        swerve.stop();
                        recording.add(t, DriveCommand.STOP, headingDeg, swerve.getX(), swerve.getY());
                        map.setRecordedPath(recording);
                        state = State.REVIEW;
                        break;
                    }
                    DriveCommand command = driver.update(gamepad2, headingDeg);
                    recording.add(t, command, headingDeg, swerve.getX(), swerve.getY());
                    swerve.drive(command);

                    telemetry.addLine(String.format(Locale.US,
                            "RECORDING slot %d:  %.1f s  (%.1f s left)", slot, t, MAX_SECONDS - t));
                    telemetry.addLine();
                    telemetry.addLine("B: stop recording");
                    telemetry.addLine();
                    telemetry.addData("Mode", driver.isFieldCentric() ? "field-centric" : "robot-centric");
                    telemetry.addData("Heading", "%.1f", headingDeg);
                    telemetry.addData("Position", "x %.1f in, y %.1f in", swerve.getX(), swerve.getY());
                    break;
                }
                case REVIEW: {
                    swerve.stop();
                    if (up || down) changeSlot(up ? 1 : -1);

                    telemetry.addLine(String.format(Locale.US,
                            "RECORDED %.1f s (%d samples)", recording.duration(), recording.size()));
                    telemetry.addLine();
                    telemetry.addLine("A: save to slot " + slot + " (replaces what's there)");
                    telemetry.addLine("D-pad up / down: choose a different slot");
                    telemetry.addLine("B: throw it away");
                    telemetry.addLine();
                    telemetry.addLine("Now: " + slotInfo);

                    if (a) {
                        try {
                            AutoStorage.save(slot, recording);
                            message = String.format(Locale.US, "Saved %.1f s to %s",
                                    recording.duration(), AutoStorage.file(slot).getPath());
                        } catch (IOException | RuntimeException e) {
                            message = "! Couldn't save: " + e.getMessage();
                        }
                        slotInfo = AutoStorage.describe(slot);
                        state = State.SETUP;
                    } else if (b) {
                        message = "Recording thrown away.";
                        state = State.SETUP;
                    }
                    break;
                }
            }
            map.update(headingDeg);
            telemetry.update();
        }
    }

    private void changeSlot(int by) {
        slot = AutoStorage.step(slot, by);
        slotInfo = AutoStorage.describe(slot);
    }
}
