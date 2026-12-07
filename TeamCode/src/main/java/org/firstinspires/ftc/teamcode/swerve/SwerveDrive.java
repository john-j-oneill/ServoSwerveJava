package org.firstinspires.ftc.teamcode.swerve;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * The four-module drivetrain: the blocks version's SquareSwerve.
 *
 * <p>Robot frame: +x right, +y forward, positive omega counter-clockwise.
 */
public class SwerveDrive {

    /**
     * How much of the servo's 0..1 position range one full module turn takes.
     * This isn't the gear ratio on its own: it also depends on how far the
     * servo actually travels across 0..1, which is often less than its rated
     * angle with the SDK's default PWM range. 1.08 comes from the Blocks version and
     * means positions 0..1 cover about 333 degrees of module rotation.
     *
     * <p>This and SERVO_OFFSETS are only defaults: once the Calibrate Swerve
     * OpMode has saved a calibration file on the hub, its values are used.
     */
    public static final double SERVO_RANGE_PER_TURN = 1.08;

    /**
     * Module positions, in the blocks version's units: a square with corners
     * at +/-1. In the robot frame above, module 0 is back-left, 1 back-right,
     * 2 front-right and 3 front-left. Switching to real dimensions
     * (inches) will make turning faster for the same stick input, so retune
     * the turn speeds if you do.
     */
    public static final double[][] MODULE_POSITIONS = {
            {-1, -1},
            {1, -1},
            {1, 1},
            {-1, 1},
    };

    /** Default steering offsets, in turns, carried over from the blocks version. */
    public static final double[] SERVO_OFFSETS = {0.45, 0.11, 0.92, 0.55};

    /*
     * Default drive encoder scaling, for odometry, worked out from the parts.
     * The "measure driving distance" step of Calibrate Swerve measures the
     * real value and saves it, which then overrides these.
     */
    /** REV HD Hex Motor (REV-41-1291): 28 encoder ticks per motor shaft turn. */
    public static final double ENCODER_TICKS_PER_MOTOR_REV = 28;
    /**
     * UltraPlanetary "12:1" (4:1 + 3:1 cartridges). The cartridges' real
     * ratios are 76:21 and 84:29, so it's about 10.48:1.
     */
    public static final double GEARBOX_RATIO = (76.0 / 21) * (84.0 / 29);
    /** Gearbox output turns per wheel turn, through any gears in the module. */
    public static final double MODULE_GEAR_RATIO = 1.0;
    public static final double WHEEL_DIAMETER_MM = 58;
    /** About 40.9 ticks per inch (1.61 per mm) with the values above. */
    public static final double TICKS_PER_INCH = ENCODER_TICKS_PER_MOTOR_REV * GEARBOX_RATIO
            * MODULE_GEAR_RATIO / (Math.PI * WHEEL_DIAMETER_MM / 25.4);

    /** Hardware names, as in the robot configuration. */
    public static final String[] MOTOR_NAMES = {"Swerve0", "Swerve1", "Swerve2", "Swerve3"};
    public static final String[] SERVO_NAMES = {"SSwerve0", "SSwerve1", "SSwerve2", "SSwerve3"};

    private final SwerveKinematics kinematics = new SwerveKinematics(MODULE_POSITIONS);
    private final SwerveModule[] modules = new SwerveModule[MODULE_POSITIONS.length];

    private SwerveCalibration calibration;
    private final SwerveOdometry odometry = new SwerveOdometry();
    private final ElapsedTime odometryClock = new ElapsedTime();

    /** Uses the calibration saved on the hub, or the defaults if there isn't one. */
    public SwerveDrive(HardwareMap hardwareMap) {
        this(hardwareMap, SwerveCalibration.load());
    }

    public SwerveDrive(HardwareMap hardwareMap, SwerveCalibration calibration) {
        for (int i = 0; i < modules.length; i++) {
            modules[i] = new SwerveModule(hardwareMap, MOTOR_NAMES[i], SERVO_NAMES[i],
                    calibration.offsets[i], calibration.scales[i]);
        }
        this.calibration = calibration;
        // Read all motor encoders in one go each loop instead of one at a time.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }

    public SwerveCalibration getCalibration() {
        return calibration;
    }

    public void setCalibration(SwerveCalibration calibration) {
        for (int i = 0; i < modules.length; i++) {
            modules[i].setCalibration(calibration.offsets[i], calibration.scales[i]);
        }
        this.calibration = calibration;
    }

    /** Sets up the hub's IMU: REV logo up, USB ports facing forward. */
    public static IMU initImu(HardwareMap hardwareMap) {
        IMU imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        return imu;
    }

    /** Zeroes the position: the robot is now at (0, 0). */
    public void resetOdometry(double headingDeg) {
        odometry.reset(readEncoders(), headingDeg);
        odometryClock.reset();
    }

    /** Call once per loop, before drive(), to keep track of the robot's position. */
    public void updateOdometry(double headingDeg) {
        double dt = odometryClock.seconds();
        odometryClock.reset();
        double[] wheelHeadings = new double[modules.length];
        for (int i = 0; i < modules.length; i++) {
            modules[i].updateEstimate(dt);
            wheelHeadings[i] = modules[i].estimatedWheelHeading();
        }
        odometry.update(readEncoders(), wheelHeadings, headingDeg, calibration.ticksPerInch);
    }

    /** Position since the last reset, inches: +x right, +y forward of the robot's start. */
    public double getX() {
        return odometry.getX();
    }

    public double getY() {
        return odometry.getY();
    }

    private double[] readEncoders() {
        double[] ticks = new double[modules.length];
        for (int i = 0; i < modules.length; i++) {
            ticks[i] = modules[i].getEncoder();
        }
        return ticks;
    }

    public void drive(DriveCommand command) {
        drive(command.vx, command.vy, command.omega);
    }

    /** Which corner each module is on, for messages. */
    public static String describe(int module) {
        String[] corners = {"back-left", "back-right", "front-right", "front-left"};
        return "Module " + module + " (" + corners[module] + ": "
                + MOTOR_NAMES[module] + " + " + SERVO_NAMES[module] + ")";
    }

    /**
     * Drive relative to the robot.
     *
     * @param vx    strafe right, motor-power units
     * @param vy    forward, motor-power units
     * @param omega turn, counter-clockwise positive
     */
    public void drive(double vx, double vy, double omega) {
        SwerveKinematics.ModuleState[] states =
                SwerveKinematics.desaturate(kinematics.toModuleStates(vx, vy, omega), 1.0);
        for (int i = 0; i < modules.length; i++) {
            modules[i].set(states[i]);
        }
    }

    public void stop() {
        drive(0, 0, 0);
    }

    public SwerveModule module(int i) {
        return modules[i];
    }

    public int moduleCount() {
        return modules.length;
    }
}
