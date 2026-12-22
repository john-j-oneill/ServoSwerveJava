package org.firstinspires.ftc.teamcode.swervo;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.swerve.Dashboard;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Measures one Swervo module's steering servo, with no gamepad, wheel off the
 * ground (an Autonomous: it fits in the 30-second timer). Uses Swervo Module
 * Test's names and settings (servo, sensor, signs, gains).
 *
 * <ol>
 *   <li><b>Open loop</b>: at each power in POWERS, both ways, it drives for
 *       DRIVE_S then cuts the power for COAST_S. For each step: the steady
 *       speed (the last third of the drive) and how far it coasts.</li>
 *   <li><b>Closed loop</b>: with Swervo Module Test's hold gains (KP, KD,
 *       MIN_POWER, MAX_POWER, DEADBAND_DEG), it steps the target through
 *       STEPS_DEG, HOLD_S each, to show overshoot and settling.</li>
 * </ol>
 * Every loop goes to /sdcard/FIRST/swervo_logs/characterize_&lt;date&gt;_&lt;time&gt;.csv,
 * and a summary to the screen at the end.
 */
@Config("Swervo Servo Characterize")
@Autonomous(name = "Swervo Servo Characterize", group = "Swervo")
public class SwervoServoCharacterize extends LinearOpMode {

    public static double[] POWERS = {0.05, 0.08, 0.1, 0.15, 0.2, 0.3, 0.4, 0.6};
    public static double DRIVE_S = 0.6;
    public static double COAST_S = 0.6;
    public static double[] STEPS_DEG = {90, -90, 180, 0};
    public static double HOLD_S = 2.0;

    private CRServo servo;
    private AS5600 i2c;
    private AnalogInput analog;
    private BufferedWriter log;
    private final ElapsedTime runClock = new ElapsedTime();
    private double lastWrapped = Double.NaN;
    /** The wheel's angle, unwrapped (it keeps counting past a turn), degrees. */
    private double unwrapped = 0;
    private double lastT = 0;
    private double lastUnwrapped = 0;
    private double rate = 0;
    private double loopMs = 0;
    /** Whether the last I2C reading was good, and how many weren't. */
    private boolean lastOk = true;
    private int badReads = 0;

    @Override
    public void runOpMode() {
        telemetry = Dashboard.wrap(telemetry);
        servo = hardwareMap.tryGet(CRServo.class, SwervoModuleTest.SERVO);
        i2c = SwervoModuleTest.USE_I2C ? hardwareMap.tryGet(AS5600.class, SwervoModuleTest.I2C_SENSOR) : null;
        analog = i2c == null ? hardwareMap.tryGet(AnalogInput.class, SwervoModuleTest.SENSOR) : null;
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        telemetry.addLine("SWERVO SERVO CHARACTERIZE (wheel off the ground, no gamepad)");
        telemetry.addLine("servo " + SwervoModuleTest.SERVO + (servo != null ? " OK" : " NOT FOUND"));
        telemetry.addLine("angle from " + (i2c != null ? "I2C " + SwervoModuleTest.I2C_SENSOR
                : analog != null ? "analog " + SwervoModuleTest.SENSOR : "NOTHING: add the AS5600"));
        telemetry.addLine("Press START: it spins the servo at several powers, then steps the target.");
        telemetry.update();
        waitForStart();
        if (servo == null || (i2c == null && analog == null)) {
            return;
        }

        String logName = openLog();
        runClock.reset();
        read();

        // 1. open loop
        List<String> summary = new ArrayList<>();
        double deadband = Double.NaN;
        double stillAt = 0;
        for (double p : POWERS) {
            for (int dir : new int[]{1, -1}) {
                if (!opModeIsActive()) break;
                double power = dir * p;
                double speed = runFor(DRIVE_S, power, "drive", Double.NaN);
                double atCut = unwrapped;
                runFor(COAST_S, 0, "coast", Double.NaN);
                double coast = unwrapped - atCut;
                if (Double.isNaN(deadband)) {
                    if (Math.abs(speed) > 20) {
                        deadband = p;
                    } else {
                        stillAt = p;
                    }
                }
                summary.add(String.format(Locale.US, "%+.2f: %5.0f deg/s, coasts %4.0f deg", power, speed, coast));
            }
        }

        // 2. closed loop, with Swervo Module Test's hold gains
        List<String> steps = new ArrayList<>();
        for (double target : STEPS_DEG) {
            if (!opModeIsActive()) break;
            steps.add(holdStep(target));
        }
        servo.setPower(0);
        closeLog();

        while (opModeIsActive()) {
            telemetry.addLine("DONE. Log: " + logName);
            telemetry.addData("Loop", "%.0f ms", loopMs);
            telemetry.addData("Bad I2C reads", "%d (skipped; the wheel held still)", badReads);
            telemetry.addLine(Double.isNaN(deadband) ? "It never turned faster than 20 deg/s."
                    : String.format(Locale.US, "Starts turning between %.2f (still) and %.2f (moving): "
                    + "MIN_POWER about there.", stillAt, deadband));
            telemetry.addLine("Open loop (power: steady speed, coast after the cut):");
            for (String s : summary) telemetry.addLine("  " + s);
            telemetry.addLine(String.format(Locale.US, "Hold steps (KP %.4f KD %.4f MIN %.2f MAX %.2f):",
                    SwervoModuleTest.KP, SwervoModuleTest.KD, SwervoModuleTest.MIN_POWER, SwervoModuleTest.MAX_POWER));
            for (String s : steps) telemetry.addLine("  " + s);
            telemetry.update();
            sleep(200);
        }
    }

    /** Runs the servo at a fixed power for a time, logging; returns the speed over its last third. */
    private double runFor(double seconds, double power, String phase, double target) {
        servo.setPower(SwervoModuleTest.SERVO_SIGN * power);
        double start = runClock.seconds();
        double markT = Double.NaN;
        double markAngle = 0;
        while (opModeIsActive() && runClock.seconds() - start < seconds) {
            read();
            if (Double.isNaN(markT) && runClock.seconds() - start > seconds * 2 / 3) {
                markT = runClock.seconds();
                markAngle = unwrapped;
            }
            write(phase, power, target, Double.NaN);
        }
        double t = runClock.seconds();
        return Double.isNaN(markT) || t - markT < 1e-3 ? 0 : (unwrapped - markAngle) / (t - markT);
    }

    /** Steers to a target with the hold gains for HOLD_S; returns a line on how it went. */
    private String holdStep(double target) {
        double start = runClock.seconds();
        double startError = Double.NaN;
        double maxOvershoot = 0;
        double settledAt = Double.NaN;
        double finalError = 0;
        while (opModeIsActive() && runClock.seconds() - start < HOLD_S) {
            read();
            double angle = SwervoSteering.wrap180(unwrapped);
            SwervoSteering.Plan plan = SwervoSteering.plan(angle, target, SwervoModuleTest.ALLOW_FLIP);
            double power = !lastOk ? 0 : SwervoSteering.pdPower(plan.errorDeg, rate, SwervoModuleTest.KP, SwervoModuleTest.KD,
                    SwervoModuleTest.MIN_POWER, SwervoModuleTest.MAX_POWER, SwervoModuleTest.DEADBAND_DEG);
            servo.setPower(SwervoModuleTest.SERVO_SIGN * power);
            if (Double.isNaN(startError)) startError = plan.errorDeg;
            // past the target: the error's sign flipped from where it started
            if (Math.signum(plan.errorDeg) == -Math.signum(startError)) {
                maxOvershoot = Math.max(maxOvershoot, Math.abs(plan.errorDeg));
            }
            if (Math.abs(plan.errorDeg) <= SwervoModuleTest.DEADBAND_DEG + 1) {
                if (Double.isNaN(settledAt)) settledAt = runClock.seconds() - start;
            } else {
                settledAt = Double.NaN;
            }
            finalError = plan.errorDeg;
            write("hold", power, target, plan.errorDeg);
        }
        return String.format(Locale.US, "to %4.0f: overshoot %4.0f deg, %s, ends %+.1f deg", target, maxOvershoot,
                Double.isNaN(settledAt) ? "never settled" : String.format(Locale.US, "settled at %.2f s", settledAt),
                finalError);
    }

    /** Reads the angle and keeps the unwrapped angle and rate up to date. */
    private void read() {
        double sensorDeg;
        if (i2c != null) {
            // a reading only counts if the chip says it sees the magnet: a bad wire reads zeros
            AS5600.Reading reading = i2c.read();
            lastOk = reading.ok();
            if (!lastOk) {
                badReads++;
                return;
            }
            sensorDeg = reading.degrees();
        } else {
            sensorDeg = SwervoSteering.sensorDegrees(analog.getVoltage(), SwervoModuleTest.FULL_SCALE_VOLTS);
        }
        double wrapped = SwervoSteering.wheelDegrees(sensorDeg, SwervoModuleTest.ZERO_DEG, SwervoModuleTest.SENSOR_SIGN);
        double t = runClock.seconds();
        if (!Double.isNaN(lastWrapped)) {
            unwrapped += SwervoSteering.delta(lastWrapped, wrapped);
        } else {
            unwrapped = wrapped;
        }
        lastWrapped = wrapped;
        double dt = t - lastT;
        if (dt > 1e-4) {
            double raw = (unwrapped - lastUnwrapped) / dt;
            rate += 0.3 * (raw - rate);
            loopMs += 0.1 * (dt * 1000 - loopMs);
        }
        lastT = t;
        lastUnwrapped = unwrapped;
    }

    private String openLog() {
        try {
            File folder = new File(AppUtil.FIRST_FOLDER, "swervo_logs");
            folder.mkdirs();
            File file = new File(folder, "characterize_"
                    + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv");
            log = new BufferedWriter(new FileWriter(file));
            log.write("t_s,phase,power,target_deg,angle_unwrapped_deg,angle_deg,error_deg,rate_dps,kp,kd,min_power,max_power\n");
            return file.getAbsolutePath();
        } catch (IOException e) {
            log = null;
            return "couldn't open the log: " + e.getMessage();
        }
    }

    private void write(String phase, double power, double target, double error) {
        if (log == null) return;
        try {
            log.write(String.format(Locale.US, "%.4f,%s,%.3f,%.1f,%.2f,%.2f,%.2f,%.1f,%.5f,%.5f,%.3f,%.3f%n",
                    runClock.seconds(), phase, power, target, unwrapped, SwervoSteering.wrap180(unwrapped), error,
                    rate, SwervoModuleTest.KP, SwervoModuleTest.KD, SwervoModuleTest.MIN_POWER,
                    SwervoModuleTest.MAX_POWER));
        } catch (IOException e) {
            log = null;
        }
    }

    private void closeLog() {
        if (log == null) return;
        try {
            log.close();
        } catch (IOException ignored) {
            // nothing more to do
        }
        log = null;
    }
}
