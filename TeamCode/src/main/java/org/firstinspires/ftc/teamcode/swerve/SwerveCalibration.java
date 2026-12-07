package org.firstinspires.ftc.teamcode.swerve;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.IOException;
import java.io.StringReader;
import java.io.StringWriter;
import java.util.Locale;
import java.util.Properties;

/**
 * Each module's steering calibration, saved on the hub so it survives
 * restarts and reinstalls. The file is
 * {@code /sdcard/FIRST/settings/swerve_calibration.properties}; the Calibrate
 * Swerve OpMode writes it and SwerveDrive reads it at init. Without a file,
 * the defaults from the Blocks version are used.
 *
 * <p>Per module:
 * <ul>
 *   <li><b>offset</b>, in turns: shifts where each heading lands on the servo.</li>
 *   <li><b>scale</b>: how much of the servo's 0..1 range one full module turn
 *       takes (see {@link SwerveDrive#SERVO_RANGE_PER_TURN}).</li>
 * </ul>
 * And for the whole robot, <b>ticksPerInch</b>: drive encoder ticks per inch
 * the robot travels, for odometry.
 */
public final class SwerveCalibration {

    public static final String FILE_NAME = "swerve_calibration.properties";

    /** Scales outside this range mean a measurement went wrong. */
    public static final double MIN_SCALE = 0.5;
    public static final double MAX_SCALE = 2.0;

    public final double[] offsets;
    public final double[] scales;
    public final double ticksPerInch;
    /** Where the values came from, for telemetry. */
    public final String source;

    public SwerveCalibration(double[] offsets, double[] scales, double ticksPerInch, String source) {
        this.offsets = offsets.clone();
        this.scales = scales.clone();
        this.ticksPerInch = ticksPerInch;
        this.source = source;
    }

    public static SwerveCalibration defaults() {
        double[] scales = new double[SwerveDrive.SERVO_OFFSETS.length];
        java.util.Arrays.fill(scales, SwerveDrive.SERVO_RANGE_PER_TURN);
        return new SwerveCalibration(SwerveDrive.SERVO_OFFSETS, scales, SwerveDrive.TICKS_PER_INCH,
                "defaults in SwerveDrive.java");
    }

    public static File file() {
        return AppUtil.getInstance().getSettingsFile(FILE_NAME);
    }

    /** Reads the file, using the default for any module or value it lacks. */
    public static SwerveCalibration load() {
        File f = file();
        if (!f.exists()) {
            return defaults();
        }
        try {
            return parse(ReadWriteFile.readFileOrThrow(f), f.getPath());
        } catch (IOException | RuntimeException e) {
            SwerveCalibration d = defaults();
            return new SwerveCalibration(d.offsets, d.scales, d.ticksPerInch,
                    "defaults (couldn't read " + f.getPath() + ": " + e.getMessage() + ")");
        }
    }

    public void save() throws IOException {
        File f = file();
        // A fresh Control Hub may not have /sdcard/FIRST/settings yet.
        File dir = f.getParentFile();
        if (dir != null && !dir.isDirectory() && !dir.mkdirs()) {
            throw new IOException("couldn't create " + dir.getPath());
        }
        ReadWriteFile.writeFileOrThrow(f, format());
    }

    /** Parses the file's text. No FTC classes, so it can be unit-tested. */
    public static SwerveCalibration parse(String text, String source) throws IOException {
        Properties p = new Properties();
        p.load(new StringReader(text));
        SwerveCalibration d = defaults();
        double[] offsets = d.offsets.clone();
        double[] scales = d.scales.clone();
        for (int i = 0; i < offsets.length; i++) {
            offsets[i] = Double.parseDouble(p.getProperty("module" + i + ".offset", String.valueOf(offsets[i])));
            scales[i] = Double.parseDouble(p.getProperty("module" + i + ".scale", String.valueOf(scales[i])));
        }
        double ticksPerInch = Double.parseDouble(p.getProperty("ticksPerInch", String.valueOf(d.ticksPerInch)));
        return new SwerveCalibration(offsets, scales, ticksPerInch, source);
    }

    public String format() throws IOException {
        Properties p = new Properties();
        for (int i = 0; i < offsets.length; i++) {
            p.setProperty("module" + i + ".offset", String.format(Locale.US, "%.4f", offsets[i]));
            p.setProperty("module" + i + ".scale", String.format(Locale.US, "%.4f", scales[i]));
        }
        p.setProperty("ticksPerInch", String.format(Locale.US, "%.3f", ticksPerInch));
        StringWriter w = new StringWriter();
        p.store(w, "Swerve steering calibration, written by the Calibrate Swerve OpMode");
        return w.toString();
    }

    public SwerveCalibration with(int module, double offset, double scale, String source) {
        SwerveCalibration c = new SwerveCalibration(offsets, scales, ticksPerInch, source);
        c.offsets[module] = offset;
        c.scales[module] = scale;
        return c;
    }

    public SwerveCalibration withTicksPerInch(double newTicksPerInch, String source) {
        return new SwerveCalibration(offsets, scales, newTicksPerInch, source);
    }

    /**
     * Works out a module's offset and scale from two servo positions where
     * the wheel points straight ahead, half a turn apart.
     *
     * @param forwardServo the one where positive motor power drives the robot forward
     * @param otherServo   the other one, after turning the module 180 degrees
     * @return {offset, scale}
     */
    public static double[] fromMeasurements(double forwardServo, double otherServo) {
        double scale = 2 * Math.abs(otherServo - forwardServo);
        // Forward is heading +90 degrees, which SteeringMath calls 0.75 turns.
        double forwardTurns = SteeringMath.headingToTurns(Math.PI / 2);
        double offset = SteeringMath.wrap01(forwardServo / scale - forwardTurns);
        return new double[]{offset, scale};
    }

    public static boolean scaleLooksRight(double scale) {
        return scale >= MIN_SCALE && scale <= MAX_SCALE;
    }
}
