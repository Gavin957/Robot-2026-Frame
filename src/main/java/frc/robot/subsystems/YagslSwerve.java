/*  Import relevant classes.
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;



// Example SwerveDrive class
public class SwerveDrive extends SubsystemBase
{

    // Attributes
    SwerveDriveKinematics kinematics;
    SwerveDriveOdometry   odometry;
    Gyroscope             gyro; // Psuedo-class representing a gyroscope.
    SwerveModule[]        swerveModules; // Psuedo-class representing swerve modules.
    
    // Constructor
    public SwerveDrive() 
    {
    
        swerveModules = new SwerveModule[4]; // Psuedo-code; Create swerve modules here.
        
        // Create SwerveDriveKinematics object
        // 12.5in from center of robot to center of wheel.
        // 12.5in is converted to meters to work with object.
        // Translation2d(x,y) == Translation2d(front, left)
        kinematics = new SwerveDriveKinematics(
            new Translation2d(Units.inchesToMeters(12.5), Units.inchesToMeters(12.5)), // Front Left
            new Translation2d(Units.inchesToMeters(12.5), Units.inchesToMeters(-12.5)), // Front Right
            new Translation2d(Units.inchesToMeters(-12.5), Units.inchesToMeters(12.5)), // Back Left
            new Translation2d(Units.inchesToMeters(-12.5), Units.inchesToMeters(-12.5))  // Back Right
        );
        
        gyro = new Gyroscope(); // Psuedo-constructor for generating gyroscope.

        // Create the SwerveDriveOdometry given the current angle, the robot is at x=0, r=0, and heading=0
        odometry = new SwerveDriveOdometry(
            kinematics,
            gyro.getAngle(), // returns current gyro reading as a Rotation2d
            new SwerveModulePosition[]{new SwerveModulePosition(), new SwerveModulePosition(), new SwerveModulePosition(), new SwerveModulePosition},
            // Front-Left, Front-Right, Back-Left, Back-Right
            new Pose2d(0,0,new Rotation2d()) // x=0, y=0, heading=0
        );
            
    }
    
    // Simple drive function
    public void drive()
    {
        // Create test ChassisSpeeds going X = 14in, Y=4in, and spins at 30deg per second.
        ChassisSpeeds testSpeeds = new ChassisSpeeds(Units.inchesToMeters(14), Units.inchesToMeters(4), Units.degreesToRadians(30));
        
        // Get the SwerveModuleStates for each module given the desired speeds.
        SwerveModuleState[] swerveModuleStates = kinematics.toSwerveModuleStates(testSpeeds);
        // Output order is Front-Left, Front-Right, Back-Left, Back-Right
        
        swerveModules[0].setState(swerveModuleStates[0]);
        swerveModules[1].setState(swerveModuleStates[1]);
        swerveModules[2].setState(swerveModuleStates[2]);
        swerveModules[3].setState(swerveModuleStates[3]);
    }
    
    // Fetch the current swerve module positions.
    public SwerveModulePosition[] getCurrentSwerveModulePositions()
    {
        return new SwerveModulePosition[]{
            new SwerveModulePosition(swerveModules[0].getDistance(), swerveModules[0].getAngle()), // Front-Left
            new SwerveModulePosition(swerveModules[1].getDistance(), swerveModules[1].getAngle()), // Front-Right
            new SwerveModulePosition(swerveModules[2].getDistance(), swerveModules[2].getAngle()), // Back-Left
            new SwerveModulePosition(swerveModules[3].getDistance(), swerveModules[3].getAngle())  // Back-Right
        };
    }
    
    @Override
    public void periodic()
    {
        // Update the odometry every run.
        odometry.update(gyro.getAngle(),  getCurrentSwerveModulePositions());
    }
    
} */




/*package frc.robot.subsystems;

import com.choreo.lib.swerve.SwerveDrive;
import com.choreo.lib.swerve.SwerveModuleConfig;
import com.choreo.lib.swerve.SwerveModuleLocation;

import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class YagslSwerve extends SubsystemBase {

    private final SwerveDrive swerve;
    private final Pigeon2 pigeon;

    public YagslSwerve() {
        // Pigeon2 on CAN ID 11
        pigeon = new Pigeon2(11);

        // === Robot geometry (in meters) ===
        // 30" long (0.381 half-length) and 24.5" wide (0.311 half-width)
        SwerveModuleLocation frontLeftLocation  = new SwerveModuleLocation( 0.381,  0.311);
        SwerveModuleLocation frontRightLocation = new SwerveModuleLocation( 0.381, -0.311);
        SwerveModuleLocation backLeftLocation   = new SwerveModuleLocation(-0.381,  0.311);
        SwerveModuleLocation backRightLocation  = new SwerveModuleLocation(-0.381, -0.311);

        // === MK4i module configs ===
        // TODO: replace with your real CAN IDs (these are placeholders!)
        // Arguments here are:
        //  SwerveModuleConfig(
        //      driveMotorId,
        //      steerMotorId,
        //      cancoderId,
        //      driveInverted,
        //      steerInverted
        //  );

        SwerveModuleConfig frontLeftConfig =
            new SwerveModuleConfig(
                26, 25, 53,
                false, false
            );

        SwerveModuleConfig frontRightConfig =
            new SwerveModuleConfig(
                27, 28, 54,
                false, false
            );

        SwerveModuleConfig backLeftConfig =
            new SwerveModuleConfig(
                23, 24, 52,
                false, false
            );

        SwerveModuleConfig backRightConfig =
            new SwerveModuleConfig(
                22, 21, 51,
                false, false
            );

        swerve = new SwerveDrive(
            frontLeftLocation,  frontLeftConfig,
            frontRightLocation, frontRightConfig,
            backLeftLocation,   backLeftConfig,
            backRightLocation,  backRightConfig,
            this::getYawRadians
        );
    }

    private double getYawRadians() {
        // YAGSL expects heading as radians, CCW+, field reference.
        return Math.toRadians(pigeon.getYaw().getValueAsDouble());
    }

    // Robot-centric drive. 
    public void driveRobotRelative(double vx, double vy, double omega) {
        swerve.driveRobotRelative(vx, vy, omega);
    }

    // Field-centric drive using Pigeon heading. 
    public void driveFieldRelative(double vx, double vy, double omega) {
        swerve.driveFieldRelative(vx, vy, omega);
    }

    public Pose2d getPose() {
        return swerve.getPose();
    }

    public void resetOdometry(Pose2d pose) {
        swerve.resetOdometry(pose);
    }

    public void zeroGyro() {
        pigeon.setYaw(0);
    }

    @Override
    public void periodic() {
        // YAGSL manages its own internal odometry when you call drive* methods.
        // If needed, you can call logging or SmartDashboard updates here.
    }
}
*/