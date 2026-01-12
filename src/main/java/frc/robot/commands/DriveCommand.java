// Basic teleop drive command for swerve.
// Limelight / vision will be added later as a separate command.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.Drivetrain;
import frc.robot.joysticks.DriverJoysticks;

public class DriveCommand extends Command {
    private final Drivetrain drivetrain;
    private final DriverJoysticks driver;

    // For now, run robot-relative. Once gyro + offsets are tuned,
    // you can flip this to true and use field-oriented.
    private boolean fieldRelative = false;

    public DriveCommand(Drivetrain drivetrain, DriverJoysticks driver) {
        this.drivetrain = drivetrain;
        this.driver = driver;
        // Tell the scheduler that this command uses the drivetrain
        addRequirements(drivetrain);
    }

    @Override
    public void execute() {
        // Ask DriverJoysticks for chassis speeds.
        // We pass a dummy heading here because fieldRelative = false,
        // so DriverJoysticks will ignore the heading.
        ChassisSpeeds speeds =
            driver.getChassisSpeeds(fieldRelative, Rotation2d.fromDegrees(0.0));

        // Drive the robot using the Drivetrain kinematics.
        // 0.02 is the normal TimedRobot loop period in seconds (20ms).
        drivetrain.drive(
            speeds.vxMetersPerSecond,
            speeds.vyMetersPerSecond,
            speeds.omegaRadiansPerSecond,
            fieldRelative,
            0.02
        );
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
