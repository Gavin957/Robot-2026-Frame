
package frc.robot.commands;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Drivetrain;
import frc.robot.SwerveDriveSubsystem;

public class SwerveDriveCommand extends Command {

    
    //private final SwerveDriveSubsystem drive;
    private final Joystick joystick;

   
    public SwerveDriveCommand(SwerveDriveSubsystem drive, Joystick joystick) {
      //  this.drive = drive;
        this.joystick = joystick;
    }

    @Override
    public void execute() {
        double x = -joystick.getRawAxis(1); // Forward/back
        double y = -joystick.getRawAxis(0); // Left/right
        double rot = -joystick.getRawAxis(4); // Rotation (twist)

        // Deadband
        if (Math.abs(x) < 0.05) x = 0;
        if (Math.abs(y) < 0.05) y = 0;
        if (Math.abs(rot) < 0.05) rot = 0;

        //Drivetrain.drive(x, y, rot, true);
    }
}