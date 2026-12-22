package org.firstinspires.ftc.teamcode.swervo;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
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
 * Bench test for one Swervo module: its drive motor, its continuous-rotation
 * steering servo and the AS5600 that reads the wheel's angle. Wheel off the
 * ground. Names and gains are Dashboard settings ("Swervo Module Test"), so
 * any slot can be tested.
 *
 * <p>Configuration (on the Driver Station): the motor (default Swerve1), the
 * servo as a <b>Continuous Rotation Servo</b> (default SSwerve1), and the
 * AS5600 as an <b>Analog Input</b> on the analog port it's plugged into
 * (default Steer2) and/or as an <b>AS5600 Magnetic Encoder</b> on the I2C bus
 * it's wired to (default name AS5600). Every analog input's voltage and what
 * the AS5600 says over I2C (magnet found? angle? what its OUT pin is set to)
 * show from init on, to check the wiring. Steering uses the I2C angle when
 * that answers (USE_I2C), else the analog one.
 *
 * <p>A switches between the two modes:
 * <ul>
 *   <li><b>Raw</b>: left stick X turns the servo, right stick Y spins the
 *       wheel, nothing closed-loop. Check the angle follows: turn the wheel
 *       by hand counter-clockwise (seen from above) and the angle should go
 *       up; if it goes down, set SENSOR_SIGN to -1. Then push the left stick:
 *       the screen says which SERVO_SIGN makes positive power turn it the
 *       same way the angle counts.</li>
 *   <li><b>Hold</b>: the wheel steers to a heading using the AS5600, with
 *       damping (KD) so it settles rather than swinging back and forth; if it
 *       still swings, lower KP and MIN_POWER, or raise KD. Right
 *       stick points it (up is straight ahead), or the D-pad: up 0, left 90,
 *       down 180, right -90. Left stick Y spins the wheel, run backwards when
 *       it has flipped round rather than turn more than a quarter turn.</li>
 * </ul>
 * X sets "straight ahead" to wherever the wheel points now (line it up with
 * the module first); copy the ZERO_DEG it shows into the code to keep it.
 */
@Config("Swervo Module Test")
@TeleOp(name = "Swervo Module Test", group = "Swervo")
public class SwervoModuleTest extends LinearOpMode {

    public static String MOTOR = "Swerve1";
    public static String SERVO = "SSwerve1";
    public static String SENSOR = "Steer2";
    /** The AS5600 on I2C (configured as "AS5600 Magnetic Encoder"), if it's wired that way too. */
    public static String I2C_SENSOR = "AS5600";
    /** Steer by the I2C angle when that sensor answers, else by the analog one. */
    public static boolean USE_I2C = true;

    /** The sensor's reading with the wheel straight ahead. X sets it. */
    public static double ZERO_DEG = 0;
    /** +1 if the sensor's angle goes up as the wheel turns counter-clockwise (from above), else -1. */
    public static int SENSOR_SIGN = 1;
    /** +1 if positive servo power turns the wheel counter-clockwise, else -1. */
    public static int SERVO_SIGN = -1;   // measured on the first module (with SENSOR_SIGN +1); flip both together
    /** The AS5600's output over one turn: 0 V up to this (its supply, the hub's 3.3 V). */
    public static double FULL_SCALE_VOLTS = 3.3;

    public static double KP = 0.004;
    /** Damping: power taken off per degree a second the wheel is already turning (toward the target). */
    public static double KD = 0.001;
    public static double MIN_POWER = 0.08;
    /** 0.6 spun it at about 1000 deg/s and it coasted 100 deg after cutting: keep it slower. */
    public static double MAX_POWER = 0.25;
    public static double DEADBAND_DEG = 2;
    /**
     * Past 90 degrees, aim the other way and run the wheel backwards (as driving will). Off here, so the
     * wheel points exactly where the stick does and it's plain whether it's right.
     */
    public static boolean ALLOW_FLIP = false;
    public static double DRIVE_SCALE = 0.4;
    public static double STICK_THRESHOLD = 0.5;
    /** A CSV of every loop, in /sdcard/FIRST/swervo_logs/ on the hub (adb pull it). */
    public static boolean LOG = true;

    private enum Mode { RAW, HOLD }

    @Override
    public void runOpMode() {
        telemetry = Dashboard.wrap(telemetry);
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, MOTOR);
        CRServo servo = hardwareMap.tryGet(CRServo.class, SERVO);
        AnalogInput sensor = hardwareMap.tryGet(AnalogInput.class, SENSOR);
        AS5600 i2c = hardwareMap.tryGet(AS5600.class, I2C_SENSOR);
        // one round trip a loop for the motor encoder and the analog inputs (I2C reads are separate)
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        if (motor != null) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // every analog input in the configuration, to check the AS5600s' wiring (before START too)
        List<AnalogInput> analogs = new ArrayList<>();
        List<String> analogNames = new ArrayList<>();
        for (AnalogInput a : hardwareMap.getAll(AnalogInput.class)) {
            analogs.add(a);
            StringBuilder name = new StringBuilder();   // (no String.join on the hub's Android 7)
            for (String n : hardwareMap.getNamesOf(a)) {
                name.append(name.length() > 0 ? "/" : "").append(n);
            }
            analogNames.add(name.toString());
        }

        while (opModeInInit()) {
            telemetry.addLine("SWERVO MODULE TEST (wheel off the ground)");
            telemetry.addLine(missing(motor, "motor", MOTOR, "a motor"));
            telemetry.addLine(missing(servo, "servo", SERVO, "a Continuous Rotation Servo "
                    + "(not a plain Servo)"));
            telemetry.addLine(missing(sensor, "AS5600", SENSOR, "an Analog Input on the port "
                    + "it's plugged into"));
            telemetry.addLine(i2c != null ? "AS5600 (I2C): " + I2C_SENSOR + "  OK"
                    : "AS5600 (I2C): none (optional: add \"" + I2C_SENSOR + "\" as an AS5600 Magnetic Encoder on its I2C bus)");
            telemetry.addLine();
            addAnalogs(analogs, analogNames);
            refreshI2c(i2c);
            addI2cLines();
            telemetry.addLine();
            telemetry.addLine("A: raw / hold.  X: straight ahead is here.");
            telemetry.update();
            sleep(50);
        }

        Mode mode = Mode.RAW;
        boolean lastA = false;
        boolean lastX = false;
        double target = 0;
        double minVolts = Double.MAX_VALUE;
        double maxVolts = 0;
        double lastAngle = Double.NaN;
        double rate = 0;
        double sinceMoving = 0;
        double lastAbsError = Double.NaN;
        double sinceErrorGrew = 0;
        ElapsedTime clock = new ElapsedTime();
        ElapsedTime diagnostics = new ElapsedTime();
        lastGoodSensorDeg = Double.NaN;
        badReads = 0;
        double loopMs = 0;

        BufferedWriter log = null;
        String logName = "";
        if (LOG) {
            try {
                File folder = new File(AppUtil.FIRST_FOLDER, "swervo_logs");
                folder.mkdirs();
                File file = new File(folder, "module_test_"
                        + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv");
                log = new BufferedWriter(new FileWriter(file));
                log.write("t_s,mode,source,target_deg,angle_deg,error_deg,drive_sign,rate_dps,servo_power,"
                        + "drive_power,drive_ticks,drive_tps,volts,loop_ms,kp,kd,min_power,sensor_ok,i2c_status,agc,magnitude\n");
                logName = file.getAbsolutePath();
            } catch (IOException e) {
                logName = "couldn't open the log: " + e.getMessage();
                log = null;
            }
        }
        ElapsedTime runClock = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = Math.max(1e-3, clock.seconds());
            clock.reset();
            loopMs += 0.1 * (dt * 1000 - loopMs);

            if (gamepad1.a && !lastA) {
                mode = mode == Mode.RAW ? Mode.HOLD : Mode.RAW;
                lastAbsError = Double.NaN;
            }
            lastA = gamepad1.a;

            double volts = sensor == null ? Double.NaN : sensor.getVoltage();
            boolean fromI2c = USE_I2C && i2c != null;
            // over I2C, a reading only counts if the chip says it sees the magnet: a bad wire reads zeros
            boolean sensorOk = true;
            double sensorDeg;
            if (fromI2c) {
                AS5600.Reading reading = i2c.read();
                sensorOk = reading.ok();
                weakField = sensorOk && !reading.fieldGood();
                logStatus = reading.status;
                logAgc = reading.agc;
                logMagnitude = reading.magnitude;
                if (sensorOk) {
                    lastGoodSensorDeg = reading.degrees();
                } else {
                    badReads++;
                }
                sensorDeg = lastGoodSensorDeg;
            } else {
                sensorDeg = SwervoSteering.sensorDegrees(volts, FULL_SCALE_VOLTS);
            }
            boolean haveAngle = (fromI2c || sensor != null) && !Double.isNaN(sensorDeg);
            if (gamepad1.x && !lastX && haveAngle) {
                ZERO_DEG = sensorDeg;
                target = 0;
            }
            lastX = gamepad1.x;
            double angle = SwervoSteering.wheelDegrees(sensorDeg, ZERO_DEG, SENSOR_SIGN);
            if (sensor != null) {
                minVolts = Math.min(minVolts, volts);
                maxVolts = Math.max(maxVolts, volts);
            }
            if (haveAngle && sensorOk) {
                if (!Double.isNaN(lastAngle)) {
                    // smoothed, degrees a second
                    rate += 0.3 * (SwervoSteering.delta(lastAngle, angle) / dt - rate);
                }
                lastAngle = angle;
            }

            double servoPower;
            double logError = Double.NaN;
            int logSign = 1;
            double drivePower;
            String status = "";
            if (mode == Mode.RAW) {
                servoPower = gamepad1.left_stick_x;
                drivePower = -gamepad1.right_stick_y * DRIVE_SCALE;
                if (Math.abs(servoPower) > 0.15 && Math.abs(rate) > 20) {
                    int suggested = Math.signum(rate) == Math.signum(servoPower) ? 1 : -1;
                    status = "Positive power turns it the way the angle counts: SERVO_SIGN = "
                            + suggested + (suggested == SERVO_SIGN ? " (as set)" : "  <-- CHANGE IT");
                }
            } else {
                double sx = gamepad1.right_stick_x;
                double sy = -gamepad1.right_stick_y;
                if (Math.hypot(sx, sy) > STICK_THRESHOLD) {
                    target = Math.toDegrees(Math.atan2(-sx, sy));
                }
                if (gamepad1.dpad_up) target = 0;
                if (gamepad1.dpad_left) target = 90;
                if (gamepad1.dpad_down) target = 180;
                if (gamepad1.dpad_right) target = -90;
                SwervoSteering.Plan plan = SwervoSteering.plan(angle, target, ALLOW_FLIP);
                logError = plan.errorDeg;
                logSign = plan.driveSign;
                // (the error shrinks as the angle moves toward the target, so the wheel's rate counts against it)
                double power = !(haveAngle && sensorOk) ? 0 : SwervoSteering.pdPower(plan.errorDeg, rate, KP, KD,
                        MIN_POWER, MAX_POWER, DEADBAND_DEG);
                servoPower = SERVO_SIGN * power;
                drivePower = -gamepad1.left_stick_y * DRIVE_SCALE * plan.driveSign;

                // Running away (the error keeps growing under power): the signs are wrong.
                double absError = Math.abs(plan.errorDeg);
                if (power != 0 && !Double.isNaN(lastAbsError) && absError > lastAbsError + 0.5) {
                    sinceErrorGrew += dt;
                } else if (absError < lastAbsError - 0.5 || power == 0) {
                    sinceErrorGrew = 0;
                }
                lastAbsError = absError;
                // Not turning at all under power: wiring, or MIN_POWER too low.
                sinceMoving = (power != 0 && Math.abs(rate) < 5) ? sinceMoving + dt : 0;
                if (!sensorOk) {
                    status = "I2C read bad (" + badReads + " so far): wheel stopped. Check SDA/SCL/3.3 V/GND.";
                } else if (sinceErrorGrew > 0.4) {
                    status = "Turning the WRONG way: check SENSOR_SIGN, then flip SERVO_SIGN.";
                } else if (sinceMoving > 1.5) {
                    status = "Not turning: check the servo's wiring and power, or raise MIN_POWER.";
                } else {
                    status = String.format(Locale.US, "Error %.1f deg%s", plan.errorDeg,
                            plan.driveSign < 0 ? " (flipped: wheel runs backwards)" : "");
                }
            }

            if (servo != null) servo.setPower(servoPower);
            int ticks = motor == null ? 0 : motor.getCurrentPosition();
            double tps = motor == null ? 0 : motor.getVelocity();
            if (log != null) {
                try {
                    log.write(String.format(Locale.US, "%.4f,%s,%s,%.1f,%.2f,%.2f,%d,%.1f,%.3f,%.3f,%d,%.0f,%.4f,%.1f,%.5f,%.5f,%.3f,%d,%d,%d,%d%n",
                            runClock.seconds(), mode, haveAngle ? (fromI2c ? "i2c" : "analog") : "none",
                            target, angle, logError, logSign, rate, servoPower, drivePower, ticks, tps, volts,
                            dt * 1000, KP, KD, MIN_POWER, sensorOk ? 1 : 0, logStatus, logAgc, logMagnitude));
                } catch (IOException e) {
                    logName = "log write failed: " + e.getMessage();
                    log = null;
                }
            }
            if (motor != null) motor.setPower(drivePower);

            telemetry.addData("Mode", mode == Mode.RAW ? "RAW (A for hold)" : "HOLD (A for raw)");
            if (haveAngle) {
                telemetry.addData("Angle", "%.1f deg   (target %.0f)  from %s", angle, target,
                        fromI2c ? "I2C" : "analog");
            }
            if (sensor != null) {
                telemetry.addData("Rate", "%.0f deg/s", rate);
                telemetry.addData("AS5600 analog", "%.3f V  = %.1f deg  (seen %.3f to %.3f V)",
                        volts, SwervoSteering.sensorDegrees(volts, FULL_SCALE_VOLTS), minVolts, maxVolts);
            }
            if (haveAngle) {
                telemetry.addData("ZERO_DEG", "%.1f  (X sets it; put it in the code to keep it)", ZERO_DEG);
            }
            telemetry.addData("Servo power", "%.2f", servoPower);
            if (motor != null) {
                telemetry.addData("Drive", "power %.2f   ticks %d   %.0f ticks/s", drivePower,
                        ticks, tps);
            }
            if (!status.isEmpty()) telemetry.addLine(status);
            // the all-sensor diagnostics twice a second, so the steering loop stays fast
            if (diagnostics.seconds() > 0.5) {
                diagnostics.reset();
                refreshI2c(i2c);
            }
            addAnalogs(analogs, analogNames);
            addI2cLines();
            telemetry.addData("Loop", "%.0f ms", loopMs);
            if (fromI2c) telemetry.addData("Bad I2C reads", badReads);
            if (fromI2c && weakField) {
                telemetry.addLine("Magnet field too weak or strong for the AS5600: steering anyway, but the angle's "
                        + "noisier. The magnet wants to be about 0.5 to 3 mm from the chip.");
            }
            if (LOG) telemetry.addData("Log", logName);
            if (sensor != null && maxVolts - minVolts > 0.5 && maxVolts > FULL_SCALE_VOLTS + 0.05) {
                telemetry.addLine(String.format(Locale.US, "The AS5600 reads past %.2f V: raise "
                        + "FULL_SCALE_VOLTS to about %.2f.", FULL_SCALE_VOLTS, maxVolts));
            }
            telemetry.update();
        }

        if (log != null) {
            try {
                log.close();
            } catch (IOException ignored) {
                // nothing more to do
            }
        }
        if (servo != null) servo.setPower(0);
        if (motor != null) motor.setPower(0);
    }

    /** Each analog input's voltage. An AS5600 reads 0 to 3.3 V over a turn; a steady 0 V usually means no power or OUT not connected. */
    private void addAnalogs(List<AnalogInput> analogs, List<String> names) {
        for (int i = 0; i < analogs.size(); i++) {
            telemetry.addData("Analog " + names.get(i), "%.3f V", analogs.get(i).getVoltage());
        }
    }

    /** The last I2C angle the chip vouched for, and how many readings it didn't. */
    private double lastGoodSensorDeg = Double.NaN;
    private int badReads = 0;
    /** The last good I2C reading had the magnet too weak or too strong (the angle's noisier). */
    private boolean weakField = false;
    /** The last I2C reading's status, gain and field magnitude, for the log. */
    private int logStatus = -1;
    private int logAgc = -1;
    private int logMagnitude = -1;

    /** What the AS5600 said over I2C at the last refresh, as lines to show. */
    private final List<String> i2cLines = new ArrayList<>();

    /** Asks the AS5600 over I2C: whether it answers, the magnet, the angle, and what OUT is set to give. */
    private void refreshI2c(AS5600 i2c) {
        i2cLines.clear();
        if (i2c == null) {
            return;
        }
        int status = i2c.status();
        int agc = i2c.agc();
        int magnitude = i2c.magnitude();
        int conf = i2c.conf();
        if (status == 0 && agc == 0 && magnitude == 0 && conf == 0) {
            i2cLines.add("AS5600 (I2C): reads all zeros: not answering? Check SDA/SCL, 3.3 V, GND.");
            return;
        }
        String magnet = AS5600.magnetDetected(status) ? "detected" : "NOT detected";
        if (AS5600.magnetTooWeak(status)) magnet += ", too weak (closer)";
        if (AS5600.magnetTooStrong(status)) magnet += ", too strong (farther)";
        i2cLines.add(String.format(Locale.US, "I2C magnet: %s  (AGC %d, magnitude %d)", magnet, agc, magnitude));
        i2cLines.add(String.format(Locale.US, "I2C angle: raw %d = %.1f deg, filtered %d", i2c.rawAngle(),
                i2c.rawDegrees(), i2c.angle()));
        i2cLines.add(String.format(Locale.US, "I2C OUT pin: %s  (CONF 0x%04X, burned %d times)",
                AS5600.outputMode(conf), conf, i2c.burnCount()));
    }

    private void addI2cLines() {
        for (String line : i2cLines) {
            telemetry.addLine(line);
        }
    }

    private static String missing(Object device, String what, String name, String kind) {
        return device != null
                ? String.format("%s: %s  OK", what, name)
                : String.format("%s: NOT FOUND. Add \"%s\" to the configuration as %s.", what, name, kind);
    }
}
