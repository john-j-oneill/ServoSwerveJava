// IDENTIFIERS_USED=gamepad1,gamepad2,imuAsIMU,SSwerve0AsServo,SSwerve1AsServo,SSwerve2AsServo,SSwerve3AsServo,Swerve0AsDcMotor,Swerve1AsDcMotor,Swerve2AsDcMotor,Swerve3AsDcMotor

var X_Dim, Y_Dim, X_Strafe, Y_Strafe, Omega, Angle, TargetAngleDeg, MeasuredAngleDeg, Kp, Limit, x, y, Old, New, Offset, Target, Speed, SSwerve0_Yaw, SSwerve1_Yaw, SSwerve2_Yaw, SSwerve3_Yaw, RetVal, runtime, Target_Servo, ServoGearRatio, Alt_Target_Servo, TurnSpeed, yaw, DriveSpeed, SSwerve0_Offset, SSwerve1_Offset, SSwerve2_Offset, SSwerve3_Offset, leftFrontPower, rightFrontPower, leftBackPower, rightBackPower, MaxSpeed, Deadband, ChassisRadiusInches, TargetYaw, Orientation, StrafeX, StrafeY;

/**
 * Describe this function...
 */
function CalcAngle(X_Dim, Y_Dim, X_Strafe, Y_Strafe, Omega) {
  return (Math.atan2(GetVelY(X_Dim, Y_Dim, Y_Strafe, Omega), GetVelX(X_Dim, Y_Dim, X_Strafe, Omega)) / Math.PI * 180 + 180) / 360;
}

/**
 * Describe this function...
 */
function CalcSpeed(X_Dim, Y_Dim, X_Strafe, Y_Strafe, Omega) {
  return TwoNorm(GetVelX(X_Dim, Y_Dim, X_Strafe, Omega), GetVelY(X_Dim, Y_Dim, Y_Strafe, Omega));
}

/**
 * Describe this function...
 */
function WrapAngle(Angle) {
  return Math.atan2(Math.sin(Angle / 180 * Math.PI), Math.cos(Angle / 180 * Math.PI)) / Math.PI * 180;
}

/**
 * Describe this function...
 */
function AngleController(TargetAngleDeg, MeasuredAngleDeg, Kp, Limit) {
  TargetAngleDeg = WrapAngle(TargetAngleDeg);
  MeasuredAngleDeg = WrapAngle(MeasuredAngleDeg);
  if (TargetAngleDeg - MeasuredAngleDeg > 180) {
    RetVal = ((TargetAngleDeg - MeasuredAngleDeg) - 360) * Kp;
  } else if (TargetAngleDeg - MeasuredAngleDeg < -180) {
    RetVal = ((TargetAngleDeg - MeasuredAngleDeg) + 360) * Kp;
  } else {
    RetVal = (TargetAngleDeg - MeasuredAngleDeg) * Kp;
  }
  if (RetVal > Limit) {
    RetVal = Limit;
  } else if (RetVal < -Limit) {
    RetVal = -Limit;
  }
  return RetVal;
}

/**
 * Describe this function...
 */
function TwoNorm(x, y) {
  return Math.sqrt(Math.pow(x, 2) + Math.pow(y, 2));
}

/**
 * Describe this function...
 */
function GetVelX(X_Dim, Y_Dim, X_Strafe, Omega) {
  return X_Strafe + Math.cos((Math.atan2(Y_Dim, X_Dim) / Math.PI * 180 + 90) / 180 * Math.PI) * TwoNorm(X_Dim, Y_Dim) * Omega;
}

/**
 * Describe this function...
 */
function GetVelY(X_Dim, Y_Dim, Y_Strafe, Omega) {
  return Y_Strafe + Math.sin((Math.atan2(Y_Dim, X_Dim) / Math.PI * 180 + 90) / 180 * Math.PI) * TwoNorm(X_Dim, Y_Dim) * Omega;
}

/**
 * This OpMode illustrates driving a 4-motor Omni-Directional (or Holonomic) robot.
 * This code will work with either a Mecanum-Drive or an X-Drive train.
 * Note that a Mecanum drive must display an X roller-pattern when viewed from above.
 *
 * Also note that it is critical to set the correct
 * rotation direction for each motor. See details below.
 *
 * Holonomic drives provide the ability for the robot
 * to move in three axes (directions) simultaneously.
 * Each motion axis is controlled by one Joystick axis.
 *
 * 1) Axial -- Driving forward and backward -- Left-joystick Forward/Backward
 * 2) Lateral -- Strafing right and left -- Left-joystick Right and Left
 * 3) Yaw -- Rotating Clockwise and counter
 * clockwise -- Right-joystick Right and Left
 *
 * This code is written assuming that the right-side motors
 * need to be reversed for the robot to drive forward.
 * When you first test your robot, if it moves backward
 * when you push the left stick forward, then you must flip
 * the direction of all 4 motors (see code below).
 */
function runOpMode() {
  runtime = elapsedTimeAccess.create();
  // ########################################################################################
  // !!! IMPORTANT Drive Information. Test your motor directions. !!!!!
  // ########################################################################################
  //
  // Most robots need the motors on one side to be reversed to drive forward.
  // The motor reversals shown here are for a "direct drive" robot
  // (the wheels turn the same direction as the motor shaft).
  //
  // If your robot has additional gear reductions or
  // uses a right-angled drive, it's important to ensure
  // that your motors are turning in the correct direction.
  // So, start out with the reversals here, BUT
  // when you first test your robot, push the left joystick
  // forward and observe the direction the wheels turn.
  //
  // Reverse the direction (flip FORWARD <-> REVERSE ) of any wheel that runs backward.
  // Keep testing until ALL the wheels move the robot
  // forward when you push the left joystick forward.
  Swerve0AsDcMotor.setDirection("FORWARD");
  Swerve1AsDcMotor.setDirection("FORWARD");
  Swerve2AsDcMotor.setDirection("FORWARD");
  Swerve3AsDcMotor.setDirection("FORWARD");
  Swerve0AsDcMotor.setMode("RUN_USING_ENCODER");
  Swerve1AsDcMotor.setMode("RUN_USING_ENCODER");
  Swerve2AsDcMotor.setMode("RUN_USING_ENCODER");
  Swerve3AsDcMotor.setMode("RUN_USING_ENCODER");
  SSwerve0_Offset = 0.45;
  SSwerve1_Offset = 0.11;
  SSwerve2_Offset = 0.92;
  SSwerve3_Offset = 0.55;
  ServoGearRatio = 1.08;
  MaxSpeed = 0.1;
  Deadband = 0.1;
  ChassisRadiusInches = 6.5;
  TargetYaw = 0;
  // Create a RevHubOrientationOnRobot object for use with an IMU in a REV Robotics Control Hub or Expansion Hub, specifying the hub's orientation on the robot via the direction that the REV Robotics logo is facing and the direction that the USB ports are facing.
  imuAsIMU.initialize(imuParametersAccess.create(revHubOrientationOnRobotAccess.create1("UP", "FORWARD")));
  telemetryAddTextData('Status', 'Initialized');
  linearOpMode.waitForStart();
  elapsedTimeAccess.reset(runtime);
  while (linearOpMode.opModeIsActive()) {
    if (gamepad2.getY()) {
      imuAsIMU.resetYaw();
    }
    Orientation = imuAsIMU.getRobotYawPitchRollAngles();
    if (gamepad2.getLeftTrigger() > 0.2) {
      MaxSpeed = gamepad2.getLeftTrigger() / 2;
    } else {
      MaxSpeed = 0.1;
    }
    if (gamepad2.getRightTrigger() > 0.5) {
      gamepad2.setLedColor(0, 0, 1, -1);
      telemetry.addLine('Controller Override');
      StrafeX = gamepad2.getLeftStickX() * MaxSpeed;
      StrafeY = -(gamepad2.getLeftStickY() * MaxSpeed);
      TurnSpeed = -((gamepad2.getRightStickX() * MaxSpeed) / 2);
    } else {
      gamepad2.setLedColor(0, 1, 0, -1);
      StrafeX = 0;
      StrafeY = 0;
      TurnSpeed = 0;
      if (gamepad1.getA()) {
        StrafeY = -MaxSpeed;
        telemetry.addLine('A is pressed');
      }
      if (gamepad1.getB()) {
        StrafeY = MaxSpeed;
        telemetry.addLine('B is pressed');
      }
      if (gamepad1.getX()) {
        StrafeX = -MaxSpeed;
        telemetry.addLine('X is pressed');
      }
      if (gamepad1.getY()) {
        StrafeX = MaxSpeed;
        telemetry.addLine('Y is pressed');
      }
      if (gamepad1.getLeftBumper()) {
        TurnSpeed = MaxSpeed / 2;
        telemetry.addLine('LeftBump is pressed');
      }
      if (gamepad1.getRightBumper()) {
        TurnSpeed = -(MaxSpeed / 2);
        telemetry.addLine('RightBump is pressed');
      }
      if (gamepad1.getOptions()) {
        telemetry.addLine('Options is pressed');
      }
      if (gamepad1.getShare()) {
        telemetry.addLine('Share is pressed');
      }
      if (gamepad1.getBack()) {
        telemetry.addLine('DPU is pressed');
      }
      if (gamepad1.getCross()) {
        telemetry.addLine('DPL is pressed');
      }
    }
    SquareSwerve(StrafeX, StrafeY, TurnSpeed);
    telemetryAddTextData('Strafe', [miscAccess.formatNumber_withWidth(StrafeX, 4, 2),', ',miscAccess.formatNumber_withWidth(StrafeY, 4, 2)].join(''));
    telemetryAddTextData('Turn', miscAccess.formatNumber_withWidth(TurnSpeed, 4, 2));
    telemetryAddTextData('Yaw', miscAccess.formatNumber_withWidth(yawPitchRollAnglesAccess.getYaw(Orientation, "DEGREES"), 4, 2));
    telemetry.update();
  }
}

/**
 * Describe this function...
 */
function CalcNearestAngle(Old, New, Offset) {
  if (UseAlt(Old, New, Offset) == 1) {
    // Rotate 180 Deg
    RetVal = ConvertToServo(New + 0.5, Offset);
  } else {
    RetVal = ConvertToServo(New, Offset);
  }
  return RetVal;
}

/**
 * Describe this function...
 */
function ConvertToServo(Target, Offset) {
  return ((Target + Offset) % 1) * ServoGearRatio;
}

/**
 * Describe this function...
 */
function UseAlt(Old, New, Offset) {
  Target_Servo = ConvertToServo(New, Offset);
  // Rotate 180 Deg
  Alt_Target_Servo = ConvertToServo(New + 0.5, Offset);
  if (Math.abs(Target_Servo - Old) > Math.abs(Alt_Target_Servo - Old) || Target_Servo > 1) {
    RetVal = 1;
  } else {
    RetVal = 0;
  }
  return RetVal;
}

/**
 * Describe this function...
 */
function CalcMotorSpeed(Old, New, Offset, Speed) {
  if (UseAlt(Old, New, Offset) == 1) {
    RetVal = -Speed;
  } else {
    RetVal = Speed;
  }
  return RetVal;
}

/**
 * Describe this function...
 */
function SquareSwerve(X_Strafe, Y_Strafe, Omega) {
  Swerve0AsDcMotor.setDualPower(CalcMotorSpeed(SSwerve0AsServo.getPosition(), CalcAngle(-1, -1, X_Strafe, Y_Strafe, Omega), SSwerve0_Offset, CalcSpeed(-1, -1, X_Strafe, Y_Strafe, Omega)), Swerve1AsDcMotor, CalcMotorSpeed(SSwerve1AsServo.getPosition(), CalcAngle(1, -1, X_Strafe, Y_Strafe, Omega), SSwerve1_Offset, CalcSpeed(1, -1, X_Strafe, Y_Strafe, Omega)));
  Swerve2AsDcMotor.setDualPower(CalcMotorSpeed(SSwerve2AsServo.getPosition(), CalcAngle(1, 1, X_Strafe, Y_Strafe, Omega), SSwerve2_Offset, CalcSpeed(1, 1, X_Strafe, Y_Strafe, Omega)), Swerve3AsDcMotor, CalcMotorSpeed(SSwerve3AsServo.getPosition(), CalcAngle(-1, 1, X_Strafe, Y_Strafe, Omega), SSwerve3_Offset, CalcSpeed(-1, 1, X_Strafe, Y_Strafe, Omega)));
  SSwerve0AsServo.setPosition(CalcNearestAngle(SSwerve0AsServo.getPosition(), CalcAngle(-1, -1, X_Strafe, Y_Strafe, Omega), SSwerve0_Offset));
  SSwerve1AsServo.setPosition(CalcNearestAngle(SSwerve1AsServo.getPosition(), CalcAngle(1, -1, X_Strafe, Y_Strafe, Omega), SSwerve1_Offset));
  SSwerve2AsServo.setPosition(CalcNearestAngle(SSwerve2AsServo.getPosition(), CalcAngle(1, 1, X_Strafe, Y_Strafe, Omega), SSwerve2_Offset));
  SSwerve3AsServo.setPosition(CalcNearestAngle(SSwerve3AsServo.getPosition(), CalcAngle(-1, 1, X_Strafe, Y_Strafe, Omega), SSwerve3_Offset));
  telemetryAddTextData('Status', 'Driving Run Time: ' + String(elapsedTimeAccess.toText(runtime)));
  telemetryAddTextData('Front left/Right', [miscAccess.formatNumber_withWidth(leftFrontPower, 4, 2),', ',miscAccess.formatNumber_withWidth(rightFrontPower, 4, 2)].join(''));
  telemetryAddTextData('Back  left/Right', [miscAccess.formatNumber_withWidth(leftBackPower, 4, 2),', ',miscAccess.formatNumber_withWidth(rightBackPower, 4, 2)].join(''));
}

/**
 * Describe this function...
 */
function SwerveDrive(SSwerve0_Yaw, SSwerve1_Yaw, SSwerve2_Yaw, SSwerve3_Yaw, Speed) {
  Swerve0AsDcMotor.setDualPower(CalcMotorSpeed(SSwerve0AsServo.getPosition(), SSwerve0_Yaw, SSwerve0_Offset, Speed), Swerve1AsDcMotor, CalcMotorSpeed(SSwerve1AsServo.getPosition(), SSwerve1_Yaw, SSwerve1_Offset, Speed));
  Swerve2AsDcMotor.setDualPower(CalcMotorSpeed(SSwerve2AsServo.getPosition(), SSwerve2_Yaw, SSwerve2_Offset, Speed), Swerve3AsDcMotor, CalcMotorSpeed(SSwerve3AsServo.getPosition(), SSwerve3_Yaw, SSwerve3_Offset, Speed));
  SSwerve0AsServo.setPosition(CalcNearestAngle(SSwerve0AsServo.getPosition(), SSwerve0_Yaw, SSwerve0_Offset));
  SSwerve1AsServo.setPosition(CalcNearestAngle(SSwerve1AsServo.getPosition(), SSwerve1_Yaw, SSwerve1_Offset));
  SSwerve2AsServo.setPosition(CalcNearestAngle(SSwerve2AsServo.getPosition(), SSwerve2_Yaw, SSwerve2_Offset));
  SSwerve3AsServo.setPosition(CalcNearestAngle(SSwerve3AsServo.getPosition(), SSwerve3_Yaw, SSwerve3_Offset));
  telemetryAddTextData('Status', 'Driving Run Time: ' + String(elapsedTimeAccess.toText(runtime)));
  telemetryAddTextData('Front left/Right', [miscAccess.formatNumber_withWidth(leftFrontPower, 4, 2),', ',miscAccess.formatNumber_withWidth(rightFrontPower, 4, 2)].join(''));
  telemetryAddTextData('Back  left/Right', [miscAccess.formatNumber_withWidth(leftBackPower, 4, 2),', ',miscAccess.formatNumber_withWidth(rightBackPower, 4, 2)].join(''));
}

/**
 * Describe this function...
 */
function SwerveTurnInPlace() {
  SwerveDrive(0.875, 0.125, 0.375, 0.625, TurnSpeed);
}

/**
 * Describe this function...
 */
function SwerveDriveStraight() {
  SwerveDrive(yaw, yaw, yaw, yaw, DriveSpeed);
}
