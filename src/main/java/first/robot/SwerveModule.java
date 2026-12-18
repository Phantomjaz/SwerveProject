// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.trajectory.TrapezoidProfile;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANcoder;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import first.CANHelpers.CANSparkMaxController;
import first.CANHelpers.MotorKind;
import first.robot.Constants.DriveConstants;
import first.robot.Constants.ModuleConstants;

public class SwerveModule {

  private static final double MODULE_MAX_ANGULAR_VELOCITY = Drivetrain.MAX_ANGULAR_VELOCITY;
  private static final double MODULE_MAX_ANGULAR_ACCELERATION = 2 * Math.PI; // radians per second squared

  private final CANSparkMaxController driveMotor;
  private final CANSparkMaxController turningMotor;


  private final SparkMaxConfig driveConfig;
  private final SparkMaxConfig turningConfig;

  private final RelativeEncoder driveEncoder;
  private final RelativeEncoder turningEncoder;

  private double absoluteEncoderOffset;

  private final CANcoder absoluteEncoder;

  // Gains are for example purposes only - must be determined for your own robot!
  private final PIDController drivePIDController = new PIDController(ModuleConstants.kPDrive, ModuleConstants.kIDrive, ModuleConstants.kDDrive);

  // Profiled PID Controller may cause robot to turn a little slower but might also be smoother/more reliable.
  // I don't think we can know how impactful that really is until we test.
  private final ProfiledPIDController turningPIDController =
      new ProfiledPIDController(
          ModuleConstants.kPTurning,
          ModuleConstants.kITurning,
          ModuleConstants.kDTurning,
          new TrapezoidProfile.Constraints(
              MODULE_MAX_ANGULAR_VELOCITY, MODULE_MAX_ANGULAR_ACCELERATION));

  // Gains are for example purposes only - must be determined for your own robot!
  private final SimpleMotorFeedforward driveFeedforward = new SimpleMotorFeedforward(ModuleConstants.kDriveFFStatic, ModuleConstants.kDriveFFVel);
  private final SimpleMotorFeedforward turnFeedforward = new SimpleMotorFeedforward(ModuleConstants.kTurningFFStatic, ModuleConstants.kTurningFFVel);

  /**
   * Constructs a SwerveModule with a drive motor, turning motor, drive encoder and turning encoder.
   *
   * @param driveMotorChannel PWM output for the drive motor.
   * @param turningMotorChannel PWM output for the turning motor.
   * @param absoluteEncoderID DIO input for the turning encoder channel B
   */
  public SwerveModule(
      int driveMotorChannel, //CAN value for the drive motor
      int turningMotorChannel, //CAN value for the turning motor
      int absoluteEncoderID, //ID of the module's absolute encoder
      boolean isInverted, //Whether or not the swerve drive is reversed
      double encoderOffset //The offset for the absolute encoder
    ) {
    
    absoluteEncoderOffset = encoderOffset;
    driveConfig = new SparkMaxConfig();
    driveConfig.inverted(isInverted);
    turningConfig = new SparkMaxConfig();

    absoluteEncoder = new CANcoder(absoluteEncoderID,new CANBus(CANPort.CAN_D0));

    driveMotor = new CANSparkMaxController(driveMotorChannel,MotorKind.NEO50AMP,driveConfig,IdleMode.kBrake);
    turningMotor = new CANSparkMaxController(turningMotorChannel,MotorKind.NEO50AMP,turningConfig,IdleMode.kBrake);

    driveEncoder = driveMotor.getEncoder();
    turningEncoder = turningMotor.getEncoder();
  }

  double getDrivePosition(){
    //getPosition returns a Signal object which returns a Double object which returns a double type
    //I am not entirely sure that getPosition would work the same as getDistance
    return driveEncoder.getPosition().get().doubleValue();
  }

  double getTurningPosition(){
    //Same for this object
    return turningEncoder.getPosition().get().doubleValue();
  }

  double getDriveVelocity(){
    //And this one too
    return driveEncoder.getPosition().get().doubleValue();
  }

  double getTurningVelocity(){
    return turningEncoder.getPosition().get().doubleValue();
  }

  public double getAbsoluteEncoderRadRaw() {
        return absoluteEncoder.getAbsolutePosition().getValueAsDouble() * 2 * Math.PI; // shorthand for if the encoder is reversed, multiply by -1, else do nothing (multiply by 1)
  }

  public double getAbsoluteEncoderRad() {
        double angle = this.getAbsoluteEncoderRadRaw();
        angle -= absoluteEncoderOffset;

        // Normalize the angle to be between 0 and 2pi radians
        if (angle > 2 * Math.PI) {
            angle -= 2 * Math.PI;
        }
        if (angle < 0) {
            angle += 2 * Math.PI;
        }
        return angle;
    }

  /**
   * Returns the current position of the module.
   *
   * @return The current position of the module.
   */
  public SwerveModulePosition getPosition() {
    // return new SwerveModulePosition(
    //     driveEncoder.getDistance(), new Rotation2d(turningEncoder.getDistance()));

    return new SwerveModulePosition(getDrivePosition(),new Rotation2d(getTurningPosition()));
  }

  /**
   * Returns the current velocity of the module.
   *
   * @return The current velocity of the module.
   */
  public SwerveModuleVelocity getVelocity() {
    // return new SwerveModuleVelocity(
    //     driveEncoder.getRate(), new Rotation2d(turningEncoder.getDistance()));
    
    return new SwerveModuleVelocity(getDriveVelocity(),new Rotation2d(getTurningVelocity()));
  }

  /**
   * Sets the desired velocity for the module.
   *
   * @param desiredVelocity Desired velocity.
   */
  public void setDesiredVelocity(SwerveModuleVelocity desiredVelocity) {
    var encoderRotation = new Rotation2d(getTurningPosition());

    // Optimize the desired velocity to avoid spinning further than 90 degrees, then scale velocity
    // by cosine of angle error. This scales down movement perpendicular to the desired direction of
    // travel that can occur when modules change directions. This results in smoother driving.
    SwerveModuleVelocity velocity =
        desiredVelocity.optimize(encoderRotation).cosineScale(encoderRotation);

    // Calculate the drive output from the drive PID controller and feedforward.

    final double driveOutput =
        drivePIDController.calculate(getDriveVelocity(), velocity.velocity)
            + driveFeedforward.calculate(desiredVelocity.velocity);

    

    // Calculate the turning motor output from the turning PID controller and feedforward.
    final double turnOutput =
        turningPIDController.calculate(getTurningPosition(), velocity.angle.getRadians())
            + turnFeedforward.calculate(turningPIDController.getSetpoint().velocity);

    driveMotor.setThrottle(driveOutput);
    turningMotor.setThrottle(turnOutput);
  }
}
