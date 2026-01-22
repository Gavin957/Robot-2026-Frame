



/*package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.geometry.Rotation2d;

import frc.robot.subsystems.YagslSwerve;
import frc.robot.joysticks.DriverJoysticks;

public class YagslDriveCommand extends Command {

    private final YagslSwerve swerve;
    private final DriverJoysticks driver;
    private boolean fieldRelative = false; // start robot-relative for safety

    public YagslDriveCommand(YagslSwerve swerve, DriverJoysticks driver) {
        this.swerve = swerve;
        this.driver = driver;
        addRequirements(swerve);
    }

    @Override
    public void execute() {
        // For now, we pass a dummy heading when robot-relative.
        Rotation2d heading = Rotation2d.fromDegrees(0.0);

        ChassisSpeeds speeds =
            driver.getChassisSpeeds(fieldRelative, heading);

        if (fieldRelative) {
            swerve.driveFieldRelative(
                speeds.vxMetersPerSecond,
                speeds.vyMetersPerSecond,
                speeds.omegaRadiansPerSecond
            );
        } else {
            swerve.driveRobotRelative(
                speeds.vxMetersPerSecond,
                speeds.vyMetersPerSecond,
                speeds.omegaRadiansPerSecond
            );
        }
    }

    @Override
    public void end(boolean interrupted) {
        swerve.driveRobotRelative(0.0, 0.0, 0.0);
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    // Optional: call this from a button to toggle field-relative. 
    public void setFieldRelative(boolean fieldRelative) {
        this.fieldRelative = fieldRelative;
    }
}
*/