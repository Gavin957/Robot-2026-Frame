package frc.robot;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.*;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class SwerveDriveSubsystem extends SubsystemBase {


    private final SwerveDriveKinematics kinematics;
    
    private final SwerveModule[] modules;
    private final Pigeon2 gyro;

    public SwerveDriveSubsystem() {
        // Initialize Pigeon2 gyro on CAN ID 1
        gyro = new Pigeon2(0);
       

        // Initialize modules (replace with actual constants)
        
        modules = new SwerveModule[] {
            new SwerveModule(0, 0, 0), // frontLeft       Put in IDs when testing
            new SwerveModule(0, 0, 0), // frontRight
            new SwerveModule(0, 0, 0), // backLeft
            new SwerveModule(0, 0, 0)  // backRight
        };

        // Set up module positions for kinematics
        kinematics = new SwerveDriveKinematics(
            new Translation2d(0.5, 0.5),   // FL
            new Translation2d(0.5, -0.5),  // FR
            new Translation2d(-0.5, 0.5),  // BL
            new Translation2d(-0.5, -0.5)  // BR
        );
    }

    public void drive(double xSpeed, double ySpeed, double rotSpeed) {
        ChassisSpeeds speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
            xSpeed, ySpeed, rotSpeed,
            getHeadingRotation2d()
        );

        SwerveModuleState[] states = kinematics.toSwerveModuleStates(speeds);
        SwerveDriveKinematics.desaturateWheelSpeeds(states, 4.5); // Limit speed to 4.5 m/s

        for (int i = 0; i < modules.length; i++) {
            modules[i].setDesiredState(states[i]);
        }
    }

    public Rotation2d getHeadingRotation2d() {
        // Convert Pigeon2 yaw angle (in degrees) to Rotation2d
        return Rotation2d.fromDegrees(gyro.getYaw().getValueAsDouble());
    }

    public void zeroGyro() {
        gyro.setYaw(0);
    }
}
