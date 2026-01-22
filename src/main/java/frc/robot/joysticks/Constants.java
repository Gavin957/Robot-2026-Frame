//Still tuning the code 

package frc.robot.joysticks;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;

public final class Constants {

    // -------------------------------
    // Drivetrain Physical Constants
    // -------------------------------
    public static final double kMaxSpeedMetersPerSecond = 2;  // change if needed
    public static final double kMaxAngularSpeedRadiansPerSecond = Math.PI; // ~180°/sec
    public static final double JoystickDeadband = 0.12;

    // Wheelbase geometry (replace with real measurements) //change this 
    public static final double kTrackWidthMeters = 0.61;  // left-to-right distance
    public static final double kWheelBaseMeters = 0.762;   // front-to-back distance

    // -----------------------------------------
    // Swerve Drive Kinematics (4 module layout)
    // -----------------------------------------
    public static final SwerveDriveKinematics kDriveKinematics =
        new SwerveDriveKinematics(
            new Translation2d(kWheelBaseMeters / 2,  kTrackWidthMeters / 2),   // Front Left
            new Translation2d(kWheelBaseMeters / 2, -kTrackWidthMeters / 2),   // Front Right
            new Translation2d(-kWheelBaseMeters / 2, kTrackWidthMeters / 2),   // Back Left
            new Translation2d(-kWheelBaseMeters / 2, -kTrackWidthMeters / 2)   // Back Right
        );

    // -------------------------------
    // Motor / Encoder Constants
    // (fill in later as you tune)
    // -------------------------------
    public static final double kDriveGearRatio = 5.36;       
    public static final double kWheelRadiusMeters = 0.0508;   // 2 in radius (4” wheel)

    // -------------------------------
    // PID Defaults (tune later)
    // -------------------------------
    public static final double kDriveP = 1.0;
    public static final double kDriveI = 0.0;
    public static final double kDriveD = 0.0;

    public static final double kTurnP = 1.0;
    public static final double kTurnI = 0.0;
    public static final double kTurnD = 0.0;
    public static final double PhysicalMaxAccelerationUnitsPerSecond = 0.1;
    public static final double PhysicalMaxAngularAccelerationUnitsPerSecond = 0.1;
    //public static final double JoystickDeadband = 0;
}
