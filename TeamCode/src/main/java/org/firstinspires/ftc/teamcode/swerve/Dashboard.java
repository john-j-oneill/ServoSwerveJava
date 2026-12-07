package org.firstinspires.ftc.teamcode.swerve;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;

/**
 * Everything our OpModes send to FTC Dashboard goes through here, so one
 * switch turns it all off. Each OpMode starts with
 * {@code telemetry = Dashboard.wrap(telemetry);}.
 *
 * <p><b>Competitions:</b> FTC Dashboard is for practice and tuning. Rule R704
 * D of the 2026-27 competition manual allows streaming only through the
 * Driver Station app, and names FTC Dashboard among the third-party
 * logging/streaming services that are prohibited, along with any continuous
 * video stream. Our reading is that the Dashboard must be <i>off</i> on the
 * robot during competition, not just left unconnected (R704 C already
 * requires laptops to be disconnected). So before an event:
 * <ol>
 *   <li>set {@link #ENABLED} to false and redeploy, so our OpModes stop
 *       sending telemetry, the field map and the camera picture, and</li>
 *   <li>turn off the Dashboard library itself, which starts its own server
 *       with the Robot Controller app (check the Dashboard's documentation
 *       for its disable option, or build without the library),</li>
 * </ol>
 * or check with your friendly local robot inspector, or ask on the official
 * FTC Q&amp;A forum, how they want it handled.
 */
public final class Dashboard {

    /**
     * False: nothing is sent to FTC Dashboard. Telemetry goes only to the
     * Driver Station, the field map isn't drawn, and no camera picture is
     * streamed. Set this to false for competitions (see above).
     */
    public static final boolean ENABLED = true;

    private Dashboard() {
    }

    /** The Driver Station telemetry, also sent to FTC Dashboard when ENABLED. */
    public static Telemetry wrap(Telemetry telemetry) {
        if (!ENABLED) {
            return telemetry;
        }
        return new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    /** Shows a camera (for example a VisionPortal) in the Dashboard's camera view. */
    public static void streamCamera(CameraStreamSource camera) {
        streamCamera(camera, 0);
    }

    /**
     * The same, sending at most {@code maxFps} pictures a second (0 for as
     * many as there are). Does nothing when ENABLED is false.
     */
    public static void streamCamera(CameraStreamSource camera, double maxFps) {
        if (!ENABLED) {
            return;
        }
        FtcDashboard.getInstance().startCameraStream(camera, maxFps);
    }
}
