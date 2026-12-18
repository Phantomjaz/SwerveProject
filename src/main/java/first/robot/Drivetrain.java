// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import first.robot.Constants.CANAssignments;
import first.robot.Constants.DriveConstants;

import com.studica.frc.Navx;

/** Represents a swerve drive style drivetrain. */
public class Drivetrain {
  
  public static final double MAX_VELOCITY = 3.0; // 3 meters per second
  public static final double MAX_ANGULAR_VELOCITY = Math.PI; // 1/2 rotation per second

  //The absolute encoders are not currently in use, but can be if needed
  private final SwerveModule frontLeft = new SwerveModule(
    CANAssignments.FRONT_LEFT_DRIVE_MOTOR_ID,
    CANAssignments.FRONT_LEFT_STEER_MOTOR_ID,
    0,
    DriveConstants.kFrontLeftDriveEncoderReversed,
    DriveConstants.kFrontLeftDriveAbsoluteEncoderOffsetRad);
  private final SwerveModule frontRight = new SwerveModule(
    CANAssignments.FRONT_RIGHT_DRIVE_MOTOR_ID,
    CANAssignments.FRONT_RIGHT_STEER_MOTOR_ID,
    0,
    DriveConstants.kFrontRightDriveEncoderReversed,
    DriveConstants.kFrontRightDriveAbsoluteEncoderOffsetRad);
  private final SwerveModule backLeft = new SwerveModule(
    CANAssignments.BACK_LEFT_DRIVE_MOTOR_ID,
    CANAssignments.BACK_LEFT_STEER_MOTOR_ID,
    0,
    DriveConstants.kBackLeftDriveEncoderReversed,
    DriveConstants.kBackLeftDriveAbsoluteEncoderOffsetRad);
  private final SwerveModule backRight = new SwerveModule(
    CANAssignments.BACK_RIGHT_DRIVE_MOTOR_ID,
    CANAssignments.BACK_RIGHT_STEER_MOTOR_ID,
    0,
    DriveConstants.kBackRightDriveEncoderReversed,
    DriveConstants.kBackRightDriveAbsoluteEncoderOffsetRad);


  private final Navx gyro = Navx.usb(CANAssignments.navXUSB);

  Rotation2d getGyroRotation(){
    //Optional class means that you can use 'orElse' function to return a value if a null value would have been returned.
    return gyro.getRotation2d().orElse(new Rotation2d(0.0));
  }

  private final SwerveDriveOdometry odometry =
      new SwerveDriveOdometry(
          DriveConstants.kDriveKinematics,
          getGyroRotation(),
          new SwerveModulePosition[] {
            frontLeft.getPosition(),
            frontRight.getPosition(),
            backLeft.getPosition(),
            backRight.getPosition()
          });

  public Drivetrain() {
    gyro.resetYaw();
  }

  /**
   * Method to drive the robot using joystick info.
   *
   * @param xVelocity Velocity of the robot in the x direction (forward).
   * @param yVelocity Velocity of the robot in the y direction (sideways).
   * @param rot Angular rate of the robot.
   * @param fieldRelative Whether the provided x and y velocities are relative to the field.
   */
  public void drive(
      double xVelocity, double yVelocity, double rot, boolean fieldRelative, double period) {
    var chassisVelocities = new ChassisVelocities(xVelocity, yVelocity, rot);
    if (fieldRelative) {
      chassisVelocities = chassisVelocities.toRobotRelative(getGyroRotation());
    }
    chassisVelocities = chassisVelocities.discretize(period);

    var velocities =
        SwerveDriveKinematics.desaturateWheelVelocities(
            DriveConstants.kDriveKinematics.toWheelVelocities(chassisVelocities), MAX_VELOCITY);

    frontLeft.setDesiredVelocity(velocities[0]);
    frontRight.setDesiredVelocity(velocities[1]);
    backLeft.setDesiredVelocity(velocities[2]);
    backRight.setDesiredVelocity(velocities[3]);
  }
  /** Updates the field relative position of the robot. */
  public void updateOdometry() {
    odometry.update(
        getGyroRotation(),
        new SwerveModulePosition[] {
          frontLeft.getPosition(),
          frontRight.getPosition(),
          backLeft.getPosition(),
          backRight.getPosition()
        });
  }
}
