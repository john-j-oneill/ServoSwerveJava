package org.firstinspires.ftc.teamcode.swerve;

import android.graphics.Bitmap;
import android.graphics.Canvas;

import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.opencv.android.Utils;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicReference;

/**
 * Runs after the colour detectors on every camera frame: finds the towers
 * (with TowerFinder, using TowerHunter's settings) and draws what it decided
 * onto the picture, for FTC Dashboard's camera view.
 *
 * <ul>
 *   <li>Every blob: a thin outline in its own colour.</li>
 *   <li>Groups that aren't towers: a grey box saying why ("2 bands", "too flat").</li>
 *   <li>Towers: a green box with the number of colour bands.</li>
 *   <li>The target: a thick magenta box, a line from the robot's aim, and its bearing.</li>
 *   <li>A line where the ignored top of the image starts, and a status bar.</li>
 * </ul>
 *
 * <p>Add it to the VisionPortal after the detectors, so it sees their results
 * for the same frame, and stream it (not the portal) to the Dashboard. With
 * {@link Dashboard#ENABLED} false it still finds the towers, but skips the
 * drawing.
 */
public class TowerVision implements VisionProcessor, CameraStreamSource {

    /** What was found in one frame. */
    public static final class Result {
        public final List<TowerFinder.Box> blobs;
        public final List<TowerFinder.Box> groups;
        public final List<TowerFinder.Box> towers;
        /** The tower to go for, or null. */
        public final TowerFinder.Box target;

        Result(List<TowerFinder.Box> blobs, List<TowerFinder.Box> groups,
               List<TowerFinder.Box> towers, TowerFinder.Box target) {
            this.blobs = blobs;
            this.groups = groups;
            this.towers = towers;
            this.target = target;
        }
    }

    private static final Result NOTHING = new Result(Collections.<TowerFinder.Box>emptyList(),
            Collections.<TowerFinder.Box>emptyList(), Collections.<TowerFinder.Box>emptyList(), null);

    private static final Scalar WHITE = new Scalar(255, 255, 255, 255);
    private static final Scalar BLACK = new Scalar(0, 0, 0, 255);
    private static final Scalar GREY = new Scalar(200, 200, 200, 255);
    private static final Scalar GREEN = new Scalar(0, 230, 0, 255);
    private static final Scalar MAGENTA = new Scalar(255, 0, 255, 255);
    private static final int FONT = Imgproc.FONT_HERSHEY_SIMPLEX;
    private static final int STATUS_BAR_HEIGHT = 16;

    private final ColorBlobLocatorProcessor[] detectors;
    private final Scalar[] blobColours;
    private volatile boolean[] enabled;
    private volatile String status = "";
    private final AtomicReference<Result> latest = new AtomicReference<>(NOTHING);
    private final AtomicReference<Bitmap> lastFrame = new AtomicReference<>();

    /**
     * @param detectors   the colour detectors, in TowerFinder colour order
     * @param blobColours what colour to outline each detector's blobs in (RGB)
     */
    public TowerVision(ColorBlobLocatorProcessor[] detectors, Scalar[] blobColours) {
        this.detectors = detectors.clone();
        this.blobColours = blobColours.clone();
        boolean[] all = new boolean[detectors.length];
        java.util.Arrays.fill(all, true);
        this.enabled = all;
    }

    /** Which detectors to use (switched-off ones keep returning old blobs). */
    public void setEnabled(boolean[] on) {
        enabled = on.clone();
    }

    /** One line shown along the top of the picture. */
    public void setStatus(String text) {
        status = text;
    }

    /** What the latest frame showed. */
    public Result latest() {
        return latest.get();
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        lastFrame.set(Bitmap.createBitmap(width, height, Bitmap.Config.RGB_565));
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        boolean[] on = enabled;
        List<TowerFinder.Box> blobs = new ArrayList<>();
        for (int i = 0; i < detectors.length; i++) {
            if (!on[i]) continue;
            for (ColorBlobLocatorProcessor.Blob blob : detectors[i].getBlobs()) {
                if (blob.getContourArea() < TowerHunter.MIN_BLOB_AREA) continue;
                Rect r = blob.getBoxFit().boundingRect();
                blobs.add(TowerFinder.Box.ofColour(r.x, r.y, r.width, r.height, i));
            }
        }
        List<TowerFinder.Box> groups = TowerFinder.group(blobs, TowerHunter.GROUP_GAP_PX);
        List<TowerFinder.Box> towers = TowerFinder.towers(groups, TowerHunter.MIN_TOWER_HEIGHT_PX,
                TowerHunter.MIN_TALLNESS, TowerHunter.MIN_BANDS);
        Result result = new Result(blobs, groups, towers, TowerFinder.closest(towers));
        latest.set(result);

        if (!Dashboard.ENABLED) {
            // Nobody will see the picture, so don't spend time drawing it.
            return null;
        }
        draw(frame, result);
        Bitmap bitmap = Bitmap.createBitmap(frame.width(), frame.height(), Bitmap.Config.RGB_565);
        Utils.matToBitmap(frame, bitmap);
        lastFrame.set(bitmap);
        return null;
    }

    private void draw(Mat frame, Result result) {
        int w = frame.width();
        int h = frame.height();

        // Where the ignored top part of the image ends.
        int roiY = (int) Math.round((1 - TowerHunter.ROI_TOP) / 2 * h);
        if (roiY > 0) {
            Imgproc.line(frame, new Point(0, roiY), new Point(w, roiY), GREY, 1);
            text(frame, "ignored above", 4, roiY - 3, 0.35, GREY);
        }
        // The robot's aim: straight down the middle.
        Imgproc.line(frame, new Point(w / 2.0, roiY), new Point(w / 2.0, h), GREY, 1);

        for (TowerFinder.Box b : result.blobs) {
            box(frame, b, blobColours[b.colour], 1);
        }
        for (TowerFinder.Box g : result.groups) {
            String why = TowerFinder.rejectReason(g, TowerHunter.MIN_TOWER_HEIGHT_PX,
                    TowerHunter.MIN_TALLNESS, TowerHunter.MIN_BANDS);
            if (why != null) {
                box(frame, g, GREY, 1);
                text(frame, why, g.x, g.y - 3, 0.35, GREY);
            } else if (g != result.target) {
                box(frame, g, GREEN, 2);
                text(frame, "TOWER (" + g.bands() + " bands)", g.x, g.y - 3, 0.4, GREEN);
            }
        }
        TowerFinder.Box t = result.target;
        if (t != null) {
            box(frame, t, MAGENTA, 3);
            double bearing = TowerFinder.bearingDeg(t, w, TowerHunter.CAMERA_HFOV_DEG);
            String label = String.format(Locale.US, "TARGET %.0f deg %s", Math.abs(bearing),
                    Math.abs(bearing) < 1 ? "AHEAD" : bearing > 0 ? "left" : "right");
            text(frame, label, t.x, t.y - 4, 0.45, MAGENTA);
            Imgproc.line(frame, new Point(w / 2.0, h), new Point(t.centreX(), t.bottom()), MAGENTA, 2);
        }

        // Status bar.
        Imgproc.rectangle(frame, new Point(0, 0), new Point(w, STATUS_BAR_HEIGHT), BLACK, -1);
        Imgproc.putText(frame, status, new Point(4, 12), FONT, 0.4, WHITE, 1);
    }

    private static void box(Mat frame, TowerFinder.Box b, Scalar colour, int thickness) {
        Imgproc.rectangle(frame, new Point(b.x, b.y), new Point(b.right(), b.bottom()), colour, thickness);
    }

    /**
     * A label on a small dark background so it reads on any colour, kept
     * inside the picture and below the status bar.
     */
    private static void text(Mat frame, String s, double x, double y, double scale, Scalar colour) {
        int[] baseline = new int[1];
        org.opencv.core.Size size = Imgproc.getTextSize(s, FONT, scale, 1, baseline);
        double left = Math.max(2, Math.min(x, frame.width() - size.width - 2));
        double bottom = Math.max(STATUS_BAR_HEIGHT + size.height + 3, y);
        Imgproc.rectangle(frame, new Point(left - 1, bottom - size.height - 2),
                new Point(left + size.width + 1, bottom + baseline[0]), BLACK, -1);
        Imgproc.putText(frame, s, new Point(left, bottom), FONT, scale, colour, 1);
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        // Everything is drawn onto the frame itself in processFrame.
    }

    @Override
    public void getFrameBitmap(Continuation<? extends Consumer<Bitmap>> continuation) {
        continuation.dispatch(consumer -> consumer.accept(lastFrame.get()));
    }
}
