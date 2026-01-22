// Basic teleop drive command for swerve.
// Limelight / vision will be added later as a separate command.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.joysticks.DriverJoysticks;
import frc.robot.subsystems.Drivetrain;
import edu.wpi.first.wpilibj.DriverStation;

public class DriveCommand extends Command {
    private final Drivetrain drivetrain;
    private final DriverJoysticks driver;

    // For now, run robot-relative. Once gyro + offsets are tuned,
    // you can flip this to true and use field-oriented.
    private boolean fieldRelative = true;

    public DriveCommand(Drivetrain drivetrain, DriverJoysticks driver) {
        this.drivetrain = drivetrain;
        this.driver = driver;
        // Tell the scheduler that this command uses the drivetrain
        addRequirements(drivetrain);
    }

    @Override
public void execute() {
    
     // TEMP DEBUG: print joystick raw axes occasionally
     if ((int)(edu.wpi.first.wpilibj.Timer.getFPGATimestamp() * 10) % 10 == 0) { // ~1x/sec
        DriverStation.reportWarning(
            String.format(
                "DriveJoy(port1) ax0=%.2f ax1=%.2f | TurnJoy(port0) ax0=%.2f ax1=%.2f",
                driver.getDriveAxis0(), driver.getDriveAxis1(),
                driver.getTurnAxis0(), driver.getTurnAxis1()
            ),
            false
        );
    }
    // Using robot-relative for now (fieldRelative = false)
    Rotation2d heading = Rotation2d.fromDegrees(0.0);
    var speeds = driver.getChassisSpeeds(false, heading);

    drivetrain.drive(
        speeds.vxMetersPerSecond,
        speeds.vyMetersPerSecond,
        speeds.omegaRadiansPerSecond,
        false,
        0.02
        
    );
edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("vx", speeds.vxMetersPerSecond);
edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("vy", speeds.vyMetersPerSecond);
edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("omega", speeds.omegaRadiansPerSecond);

}


    @Override
    public void end(boolean interrupted) {
        // Stop the robot when this command ends.
        drivetrain.drive(0.0, 0.0, 0.0, false, 0.02);
    }

    @Override
    public boolean isFinished() {
        // Default command should never finish on its own.
        return false;
    }
}
