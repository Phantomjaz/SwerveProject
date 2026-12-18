package first.robot;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;

import com.studica.frc.UsbPort;

public class Constants {
    //TODO: Many of these constants were ported over from old projects. Update them if neccesary.
    public static final class CANAssignments{
        public static final int FRONT_LEFT_DRIVE_MOTOR_ID = 5;
        public static final int BACK_LEFT_DRIVE_MOTOR_ID = 2;
        public static final int FRONT_RIGHT_DRIVE_MOTOR_ID = 1;
        public static final int BACK_RIGHT_DRIVE_MOTOR_ID = 4;

        public static final int FRONT_LEFT_STEER_MOTOR_ID = 8;
        public static final int BACK_LEFT_STEER_MOTOR_ID = 3;
        public static final int FRONT_RIGHT_STEER_MOTOR_ID = 7;
        public static final int BACK_RIGHT_STEER_MOTOR_ID = 6;

        public static final int FRONT_LEFT_STEER_ABSOLUTE_ENCODER_ID = 10;
        public static final int BACK_LEFT_STEER_ABSOLUTE_ENCODER_ID = 9;
        public static final int FRONT_RIGHT_STEER_ABSOLUTE_ENCODER_ID = 11;
        public static final int BACK_RIGHT_STEER_ABSOLUTE_ENCODER_ID = 12;

        public static final UsbPort navXUSB = UsbPort.USB1;
    }

    public static final class DriveConstants{
        public static final boolean kFrontLeftDriveEncoderReversed = true;
        public static final boolean kBackLeftDriveEncoderReversed = true;
        public static final boolean kFrontRightDriveEncoderReversed = false;
        public static final boolean kBackRightDriveEncoderReversed = false;

        public static final double kPhysicalMaxSpeedMetersPerSecond = 6380.0 / 60.0 * (ModuleConstants.kDriveMotorGearRatio) * ModuleConstants.kWheelDiameterMeters * Math.PI; // set up for NEOs to drive

        public static final double kFrontLeftDriveAbsoluteEncoderOffsetRad = 1.4035924209153616;//2.66 + Math.PI;
        public static final double kBackLeftDriveAbsoluteEncoderOffsetRad = -0.11351457830353745;//5.24 - Math.PI;
        public static final double kFrontRightDriveAbsoluteEncoderOffsetRad = 2.408349836980457;//0.61 + Math.PI;
        public static final double kBackRightDriveAbsoluteEncoderOffsetRad = 1.4588157292792447;//5.20 - Math.PI;

        // left-to-right distance between the drivetrain wheels, should be measured from center to center AND IN METERS
        public static final double kTrackWidth = 0.61595;
        // front-back distance between drivetrain wheels, should be measured from center to center AND IN METERS 
        public static final double kWheelBase = 0.460375;
        public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
                new Translation2d(kWheelBase / 2, kTrackWidth / 2), //front left
                new Translation2d(kWheelBase / 2, -kTrackWidth / 2), //front right
                new Translation2d(-kWheelBase / 2, kTrackWidth / 2), //back left
                new Translation2d(-kWheelBase / 2, -kTrackWidth / 2)); //back right

    }

        public static final class ModuleConstants {
            public static final double kWheelDiameterMeters = 0.1016; // set up for MK5(i)
            public static final double kDriveMotorGearRatio = (14.0 / 50.0) * (27.0 / 17.0) * (15.0 / 45.0); // (set up for MK4(i) L2)
            //TODO: Tweak some of these PID values once we get the Systemcore up
            public static final double kPTurning = 0.5; //P value for turning
            public static final double kITurning = 0; //I value for turning
            public static final double kDTurning = 0; //D value for turning

            public static final double kPDrive = 1; //P value for drive
            public static final double kIDrive = 0; //I value for drive
            public static final double kDDrive = 0; //D value for drive

            public static final double kDriveFFStatic = 1;
            public static final double kTurningFFStatic = 1;

            public static final double kDriveFFVel = 3;
            public static final double kTurningFFVel = 3;
        }
}
