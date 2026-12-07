package org.firstinspires.ftc.teamcode.swerve;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;

/**
 * Sends telemetry to FTC Dashboard as well as the Driver Station. Each
 * OpMode starts with {@code telemetry = Dashboard.wrap(telemetry);}.
 *
 * <p>Needs the FTC Dashboard library in the project's Gradle files (see the
 * README). Without it, make wrap() just {@code return telemetry;} and delete
 * the two com.acmerobotics imports.
 */
public final class Dashboard {

    private Dashboard() {
    }

    public static Telemetry wrap(Telemetry telemetry) {
        return new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    /** Shows a camera (for example a VisionPortal) in the Dashboard's camera view. */
    public static void streamCamera(CameraStreamSource camera) {
        streamCamera(camera, 0);
    }

    /** The same, sending at most {@code maxFps} pictures a second (0 for as many as there are). */
    public static void streamCamera(CameraStreamSource camera, double maxFps) {
        FtcDashboard.getInstance().startCameraStream(camera, maxFps);
    }
}
