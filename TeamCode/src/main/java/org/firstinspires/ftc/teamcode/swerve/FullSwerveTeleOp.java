package org.firstinspires.ftc.teamcode.swerve;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Java port of the FullSwerve_v1 blocks OpMode. Driven from gamepad 2; see
 * TeleOpDriver for the controls. Y resets the IMU heading and zeroes the
 * odometry position.
 */
@TeleOp(name = "FullSwerve (Java)", group = "Swerve")
public class FullSwerveTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry = Dashboard.wrap(telemetry);
        SwerveDrive swerve = new SwerveDrive(hardwareMap);
        DashboardMap map = new DashboardMap(swerve);
        IMU imu = SwerveDrive.initImu(hardwareMap);
        TeleOpDriver driver = new TeleOpDriver();
        ElapsedTime runtime = new ElapsedTime();

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Calibration", swerve.getCalibration().source);
        telemetry.update();
        waitForStart();
        runtime.reset();
        swerve.resetOdometry(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));

        while (opModeIsActive()) {
            if (gamepad2.y) {
                imu.resetYaw();
                swerve.resetOdometry(0);
                map.clearTrail();
            }
            double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            swerve.updateOdometry(headingDeg);
            DriveCommand command = driver.update(gamepad2, headingDeg);
            swerve.drive(command);
            map.update(headingDeg);

            telemetry.addData("Status", "Driving Run Time: " + runtime);
            telemetry.addData("Mode", driver.isFieldCentric() ? "field-centric" : "robot-centric");
            telemetry.addData("Strafe", "%4.2f, %4.2f", command.vx, command.vy);
            telemetry.addData("Turn", "%4.2f", command.omega);
            telemetry.addData("Yaw", "%4.2f", headingDeg);
            telemetry.addData("Position", "x %.1f in, y %.1f in", swerve.getX(), swerve.getY());
            for (int i = 0; i < swerve.moduleCount(); i++) {
                SwerveModule m = swerve.module(i);
                telemetry.addData("Module " + i, "servo %4.2f  power %5.2f",
                        m.getServoPosition(), m.getPower());
            }
            telemetry.update();
        }
    }
}
