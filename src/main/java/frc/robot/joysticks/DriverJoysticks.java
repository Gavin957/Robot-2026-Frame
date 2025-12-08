package frc.robot.joysticks;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Joystick;

/**
 * 
 * - turnJoystick on port 0, driveJoystick on port 1 
 * - exposes getChassisSpeeds(fieldRelative, robotYaw)
 */
public class DriverJoysticks {
    private final Joystick turnJoystick = new Joystick(0);
    private final Joystick driveJoystick = new Joystick(1);

    // Slew limiters to make driving smoother (seconds^-1)
    private final SlewRateLimiter xLimiter = new SlewRateLimiter(Constants.PhysicalMaxAccelerationUnitsPerSecond);
    private final SlewRateLimiter yLimiter = new SlewRateLimiter(Constants.PhysicalMaxAccelerationUnitsPerSecond);
    private final SlewRateLimiter rotLimiter = new SlewRateLimiter(Constants.PhysicalMaxAngularAccelerationUnitsPerSecond);

    // Deadband helper
    private double deadband(double value, double threshold) {
        return Math.abs(value) > threshold ? value : 0.0;
    }

    /**
     * Returns desired robot-relative or field-relative chassis speeds.
     *
     * @param fieldRelative whether to return field-relative speeds
     * @param robotYaw current yaw as Rotation2d (if fieldRelative=true)
     */
    public ChassisSpeeds getChassisSpeeds(boolean fieldRelative, Rotation2d robotYaw) {
        // Example axes: left stick X = strafe, left stick Y = forward/back (invert as needed)
        double rawY = -driveJoystick.getRawAxis(1); // forward/back
        double rawX = driveJoystick.getRawAxis(0);  // left/right
        double rawRot = turnJoystick.getRawAxis(0); // rotation stick

        // deadband
        rawX = deadband(rawX, Constants.JoystickDeadband);
        rawY = deadband(rawY, Constants.JoystickDeadband);
        rawRot = deadband(rawRot, Constants.JoystickDeadband);

        // Apply slew limiting (limits change velocity changes, keep parameters in Constants)
        double xSpeed = xLimiter.calculate(rawY) * Constants.kMaxSpeedMetersPerSecond;
        double ySpeed = yLimiter.calculate(rawX) * Constants.kMaxSpeedMetersPerSecond;
        double rotSpeed = rotLimiter.calculate(rawRot) * Constants.kMaxAngularSpeedRadiansPerSecond;

        if (fieldRelative) {
            return ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, rotSpeed, robotYaw);
        } else {
            return new ChassisSpeeds(xSpeed, ySpeed, rotSpeed);
        }
    }

    // Helpful getters for buttons if you need them:
    public boolean getQuickTurnButton() {
        return turnJoystick.getRawButton(1);
    }
}








/*package frc.robot.joysticks;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.Kinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Joystick;

public class DriverJoysticks {
public Joystick turnJoystick = new Joystick(0);  
   public Joystick driveJoystick = new Joystick(1);

  SlewRateLimiter xLimiter = new SlewRateLimiter(Constants.PhysicalMaxAcclerationUnitsPerSecond);
  SlewRateLimiter yLimiter = new SlewRateLimiter(Constants.PhysicalMaxAcclerationUnitsPerSecond);
  SlewRateLimiter turningLimiter = new SlewRateLimiter(Constants.PhysicalMaxAcclerationUnitsPerSecond);

  //initialize output variables (unit: m/s)
  double xSpeed = 0;
  double ySpeed = 0;
  double turningSpeed = 0; 
  public double AddedTurningSpeed = 0;

  SwerveSubsystem DriveBase;
  public Object frontLeftState;
  public Object frontRightState;
  public Object backLeftState;
  public Object backRightState;
        
          public  SwerveModuleState[] getFieldRelativeChasisSpeed(Rotation2d RobotAngle, double XSpeedAdder, double YSpeedAdder, double ThetaSpeedAdder) {
        
            ChassisSpeeds chassisSpeeds = Kinematics.ChassisSpeeds(
                frontLeftState, frontRightState, backLeftState, backRightState);
      // Getting individual speeds
      double forward = chassisSpeeds.vxMetersPerSecond;
      double sideways = chassisSpeeds.vyMetersPerSecond;
      double angular = chassisSpeeds.omegaRadiansPerSecond;




        double attainableMaxSpeedMetersPerSecond = 5;
        SwerveModuleState[] initialStates = Constants.kDriveKinematics.toSwerveModuleStates(ChassisSpeeds.fromFieldRelativeSpeeds(getXSpeed()+XSpeedAdder, getYSpeed()+YSpeedAdder, getTurningSpeed() + ThetaSpeedAdder, RobotAngle));
        // Normilize script || Keep us from pushing pass our limits
       if(!(Math.abs(getXSpeed())==0) && !(Math.abs(getYSpeed())==0)) {
        double realMaxSpeed = 0;
        for(SwerveModuleState moduleState : initialStates) {
            realMaxSpeed = Math.max(realMaxSpeed, Math.abs(moduleState.speedMetersPerSecond));
        }
        if (realMaxSpeed > attainableMaxSpeedMetersPerSecond) {
            for (SwerveModuleState moduleState : initialStates) {
              moduleState.speedMetersPerSecond =
                  moduleState.speedMetersPerSecond / realMaxSpeed * attainableMaxSpeedMetersPerSecond;
            }
          }
       }
        return initialStates; 
    }


        public  SwerveModuleState[] AngleOverride_getFieldRelativeChasisSpeed(Rotation2d RobotAngle, double AngleOverideSpeed) {

        double attainableMaxSpeedMetersPerSecond = 5;
        SwerveModuleState[] initialStates = Constants.kDriveKinematics.ToSwerveModuleStates(ChassisSpeeds.fromFieldRelativeSpeeds(getXSpeed(), getYSpeed(), getTurningSpeed()+AngleOverideSpeed, RobotAngle));
        // Normilize script || Keep us from pushing pass our limits
       if(!(Math.abs(getXSpeed())==0) && !(Math.abs(getYSpeed())==0)) {
        double realMaxSpeed = 0;
        for(SwerveModuleState moduleState : initialStates) {
            realMaxSpeed = Math.max(realMaxSpeed, Math.abs(moduleState.speedMetersPerSecond));
        }
        if (realMaxSpeed > attainableMaxSpeedMetersPerSecond) {
            for (SwerveModuleState moduleState : initialStates) {
              moduleState.speedMetersPerSecond =
                  moduleState.speedMetersPerSecond / realMaxSpeed * attainableMaxSpeedMetersPerSecond;
            }
          }
       }
        return initialStates; 
    }


    public  SwerveModuleState[] getRobotRelativeChasisState(double XSpeedAdder, double YSpeedAdder, double ThetaSpeedAdder) {
        return  Constants.kDriveKinematics.toSwerveModuleStates(new ChassisSpeeds(-(getXSpeed()/3)+XSpeedAdder, -getYSpeed()+YSpeedAdder, getTurningSpeed()+ThetaSpeedAdder)); 
        }

    public  SwerveModuleState[] AngleOverride_getRobotRelativeChasisState(double AngleOverideSpeed) {
         return  Constants.kDriveKinematics.toSwerveModuleStates(new ChassisSpeeds(getXSpeed(), getYSpeed(), getTurningSpeed()+AngleOverideSpeed)); 
        }

        public double getXSpeed() {
            //if not in deadzone and controller is connected
                     if(Math.abs(driveJoystick.getY()) > 0.17 && driveJoystick.isConnected()) {
                     return xLimiter.calculate(driveJoystick.getY()*0.5); // Constants.topSpeedX);    
                    }
                    return 0;
                }
                public double getYSpeed() {
                    if(Math.abs(driveJoystick.getX()) > 0.17 && driveJoystick.isConnected()) {
                        return yLimiter.calculate(driveJoystick.getX()* 0.5); // Constants.topSpeedY);    
                    }
                    return 0;
                }
            
                public double getTurningSpeed() {
                    if(Math.abs(turnJoystick.getX()) > 0.17 && turnJoystick.isConnected()) {
                     return turningLimiter.calculate(turnJoystick.getX()*Constants.topSpeedTurning);    
                    }
                    return 0;
                }
}*/
