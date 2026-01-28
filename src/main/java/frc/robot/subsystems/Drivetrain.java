// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
// test commenting out this to see effects 
package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import frc.robot.SwerveModule;
import frc.robot.commands.DriveCommand;

// Represents a swerve drive style drivetrain. 
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Drivetrain extends SubsystemBase {
 
  public static final double kMaxSpeed = 4.0; // 5 meters per second look on site for information
  public static final double kMaxAngularSpeed = Math.PI; // 1/2 rotation per second
//change new 24.5 by 30
private final Translation2d m_frontLeftLocation  = new Translation2d( 0.381,  0.311);
private final Translation2d m_frontRightLocation = new Translation2d( 0.381, -0.311);
private final Translation2d m_backLeftLocation   = new Translation2d(-0.381,  0.311);
private final Translation2d m_backRightLocation  = new Translation2d(-0.381, -0.311);


  private final SwerveModule m_frontLeft = new SwerveModule(26, 25, 53);     //change to match ID on robot.
  private final SwerveModule m_frontRight = new SwerveModule(27, 28, 54);    //change to match ID on robot.
  private final SwerveModule m_backLeft = new SwerveModule(23, 24, 52);      //change to match ID on robot.
  private final SwerveModule m_backRight = new SwerveModule(22, 21, 51);     //change to match ID on robot.

  private final Pigeon2 m_gyro = new Pigeon2(11);

  private final SwerveDriveKinematics m_kinematics =
      new SwerveDriveKinematics(
          m_frontLeftLocation, m_frontRightLocation, m_backLeftLocation, m_backRightLocation);

  private final SwerveDriveOdometry m_odometry =
      new SwerveDriveOdometry(
          m_kinematics,
          m_gyro.getRotation2d(),
          new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_backLeft.getPosition(),
            m_backRight.getPosition()
          });


          
  //public Drivetrain() {
    //m_gyro.reset();
  //}

  public void alignModulesForward() {
    var forward = new edu.wpi.first.math.kinematics.SwerveModuleState(
        0.0,
        edu.wpi.first.math.geometry.Rotation2d.fromDegrees(0.0)
        
    );
    try { m_frontLeft.setDesiredState(forward); } catch (Exception e) { e.printStackTrace(); }
    try { m_frontRight.setDesiredState(forward); } catch (Exception e) { e.printStackTrace(); }
    try { m_backLeft.setDesiredState(forward); } catch (Exception e) { e.printStackTrace(); }
    try { m_backRight.setDesiredState(forward); } catch (Exception e) { e.printStackTrace(); }

    //m_frontLeft.setDesiredState(forwardState);
    // m_frontRight.setDesiredState(forwardState);
    //m_backLeft.setDesiredState(forwardState);
    //m_backRight.setDesiredState(forwardState);
}

  /**
   * Method to drive the robot using joystick info.
   *
   * @param xSpeed Speed of the robot in the x direction (forward).
   * @param ySpeed Speed of the robot in the y direction (sideways).
   * @param rot Angular rate of the robot.
   * @param fieldRelative Whether the provided x and y speeds are relative to the field.
   */// 
  public void drive(
      double xSpeed, double ySpeed, double rot, boolean fieldRelative, double periodSeconds) {
    var swerveModuleStates =
        m_kinematics.toSwerveModuleStates(
            ChassisSpeeds.discretize(
                fieldRelative
                    ? ChassisSpeeds.fromFieldRelativeSpeeds(
                        xSpeed, ySpeed, rot, m_gyro.getRotation2d())
                    : new ChassisSpeeds(xSpeed, ySpeed, rot),
                periodSeconds));
    SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, kMaxSpeed);
    m_frontLeft.setDesiredState(swerveModuleStates[0]);
    m_frontRight.setDesiredState(swerveModuleStates[1]);
    m_backLeft.setDesiredState(swerveModuleStates[2]);
    m_backRight.setDesiredState(swerveModuleStates[3]);
  }

  /** Updates the field relative position of the robot. */ // 
  public void updateOdometry() {
   
    m_odometry.update(
        Rotation2d.fromDegrees(m_gyro.getYaw().getValueAsDouble()),
        new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_backLeft.getPosition(),
          m_backRight.getPosition()
        });
  }
  public void zeroGyro() {
    m_gyro.setYaw(0);
}


} 


/* SwerveDriveSubsystems.java
package frc.robot;

import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.joysticks.Constants;

public class SwerveDriveSubsystem extends SubsystemBase {

    //private final SwerveModule[] modules;
    //private final Pigeon2 gyro;

    //public SwerveDriveSubsystem() {
        //gyro = new Pigeon2(11);

         modules = new SwerveModule[] { //21,25,51 FL |||| 23,27,53 FR |||| 22,26,52 BL |||| 24,28,54 BR
            new SwerveModule(21, 25, 51), // FL
            new SwerveModule(23, 27, 53), // FR
            new SwerveModule(22, 26, 52), // BL
            new SwerveModule(24, 28, 54)  // BR
        }; 
    //}

    /*
     * Drive the robot. If fieldRelative is true, the subsystem will interpret the ChassisSpeeds
     * as field-relative using the gyro heading. If false, speeds are robot-relative.
     */ //
   // public void drive(ChassisSpeeds speeds, boolean fieldRelative) {
     //   var effectiveSpeeds = fieldRelative
       //     ? ChassisSpeeds.fromFieldRelativeSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond, getHeading())
         //   : speeds;

      //  SwerveModuleState[] states = Constants.kDriveKinematics.toSwerveModuleStates(effectiveSpeeds);
      //  edu.wpi.first.math.kinematics.SwerveDriveKinematics.desaturateWheelSpeeds(states, Constants.kMaxSpeedMetersPerSecond);

       // for (int i = 0; i < modules.length; i++) {
       //     modules[i].setDesiredState(states[i]);
       // }
    //}

   // public Rotation2d getHeading() {
   //     return Rotation2d.fromDegrees(gyro.getYaw().getValueAsDouble());
   // }

   // public void zeroGyro() {
   //     gyro.setYaw(0);
    //}

   // public void drive(double x, double y, double rot, boolean fieldRelative) {
  //      drive(new ChassisSpeeds(x, y, rot), fieldRelative);
    //}
//}
 