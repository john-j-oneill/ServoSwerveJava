package org.firstinspires.ftc.teamcode.swerve;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/** One swerve module: a drive motor plus a steering servo. */
@Config("Swerve Module")
public class SwerveModule {

    /**
     * Below this wheel speed the module keeps its current heading instead of
     * steering. The blocks version swung every module to the same heading
     * whenever the sticks were let go, because atan2(0, 0) is 0.
     */
    public static double HOLD_HEADING_BELOW_SPEED = 0.005;

    /**
     * Roughly how fast the steering servo moves, in servo position per
     * second, for guessing where the wheel actually points while it turns.
     * An MG996R does about 60 degrees in 0.17 s at 4.8 V, and positions 0..1
     * are about 160 degrees of servo travel, so about 2 per second. Raise it
     * if odometry lags behind on turns, lower it if it leads.
     */
    public static double SERVO_SPEED_PER_SECOND = 2.0;

    private final DcMotorEx drive;
    private final Servo steer;
    private double offset;
    private double servoPerTurn;

    /** Last position sent to the servo; NaN until the first one. */
    private double servoPosition = Double.NaN;
    private double lastPower = 0;
    /** Where we guess the servo actually is, moving toward servoPosition. */
    private double estimatedServo = Double.NaN;

    public SwerveModule(HardwareMap hardwareMap, String motorName, String servoName,
                        double offset, double servoPerTurn) {
        drive = hardwareMap.get(DcMotorEx.class, motorName);
        steer = hardwareMap.get(Servo.class, servoName);
        this.offset = offset;
        this.servoPerTurn = servoPerTurn;

        drive.setDirection(DcMotorSimple.Direction.FORWARD);
        drive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void setCalibration(double offset, double servoPerTurn) {
        this.offset = offset;
        this.servoPerTurn = servoPerTurn;
    }

    public void set(SwerveKinematics.ModuleState state) {
        if (state.speed < HOLD_HEADING_BELOW_SPEED) {
            setRawPower(0);
            return;
        }
        setRawPower(state.speed * steer(state.angleRad));
    }

    /**
     * Points the wheel along a heading without changing its power.
     *
     * @return +1 if the wheel faces that way, -1 if it faces the opposite way
     *         and has to run backwards
     */
    public double steer(double angleRad) {
        SteeringMath.Target target =
                SteeringMath.choose(servoPosition, angleRad, offset, servoPerTurn);
        setRawServo(target.servoPosition);
        return target.wheelDirection;
    }

    /** Sends a servo position directly, ignoring the calibration. */
    public void setRawServo(double position) {
        servoPosition = Math.max(0, Math.min(1, position));
        steer.setPosition(servoPosition);
    }

    /** Sets motor power directly. Only talks to the hub when it changes: each write takes loop time. */
    public void setRawPower(double power) {
        if (power != lastPower) {
            drive.setPower(power);
            lastPower = power;
        }
    }

    /** Moves the guess of where the servo is toward where it was told to go. */
    public void updateEstimate(double dtSeconds) {
        if (Double.isNaN(servoPosition)) {
            return;
        }
        if (Double.isNaN(estimatedServo)) {
            // No idea where it started: assume it's already there.
            estimatedServo = servoPosition;
            return;
        }
        double maxMove = SERVO_SPEED_PER_SECOND * dtSeconds;
        double error = servoPosition - estimatedServo;
        estimatedServo += Math.max(-maxMove, Math.min(maxMove, error));
    }

    /** Which way we guess the wheel points right now, radians, robot frame. */
    public double estimatedWheelHeading() {
        double servo = Double.isNaN(estimatedServo) ? 0 : estimatedServo;
        return SteeringMath.servoToHeading(servo, offset, servoPerTurn);
    }

    public int getEncoder() {
        return drive.getCurrentPosition();
    }

    public double getServoPosition() {
        return servoPosition;
    }

    public double getPower() {
        return lastPower;
    }

    public DcMotorEx getMotor() {
        return drive;
    }
}
