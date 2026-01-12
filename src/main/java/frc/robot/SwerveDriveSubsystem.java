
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

       /*  modules = new SwerveModule[] { //21,25,51 FL |||| 23,27,53 FR |||| 22,26,52 BL |||| 24,28,54 BR
            new SwerveModule(21, 25, 51), // FL
            new SwerveModule(23, 27, 53), // FR
            new SwerveModule(22, 26, 52), // BL
            new SwerveModule(24, 28, 54)  // BR
        }; */
    //}

    /**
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
    }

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
