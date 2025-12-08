package frc.robot.joysticks;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;

public class Constants {

    public static final double PhysicalMaxAcclerationUnitsPerSecond = 4.5;
    public static final double PhysicalMaxAccelerationUnitsPerSecond = 4.0;
    public static final double PhysicalMaxAngularAccelerationUnitsPerSecond = 1.0;
    public static final double JoystickDeadband = 0.0;
    public static Object kDriveKinematics;
    public static double topSpeedTurning;
    public static double kMaxSpeedMetersPerSecond;
    public static double kMaxAngularSpeedRadiansPerSecond;
    public static SwerveModuleState[] kDriveKinematics(ChassisSpeeds fromFieldRelativeSpeeds) {
        throw new UnsupportedOperationException("Unimplemented method 'kDriveKinematics'");
    }

}
