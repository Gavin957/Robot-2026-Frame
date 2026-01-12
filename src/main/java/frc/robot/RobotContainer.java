package frc.robot;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.commands.DriveCommand;
import frc.robot.joysticks.DriverJoysticks;
import edu.wpi.first.wpilibj2.command.InstantCommand;
//import edu.wpi.first.wpilibj2.command.button.JoystickButton;

public class RobotContainer {
Command apriltag_seen;
    private final Drivetrain drivetrain = new Drivetrain();
    private final DriverJoysticks driverJoysticks = new DriverJoysticks();
    private final DriveCommand driveCommand = new DriveCommand(drivetrain, driverJoysticks);
  private final Limelight limelight = new Limelight();

   // public RobotContainer() {
       // configureBindings();
        // default command
      //  drivetrain.setDefaultCommand(driveCommand);
    //} 

    

    
    public RobotContainer() {
        configureBindings();
        drivetrain.setDefaultCommand(driveCommand);
    }
    
    

private void configureBindings() {
    var driver = new Joystick(0);

   // new JoystickButton(driver, 1)
    //    .onTrue(new InstantCommand(drivetrain::zeroGyro));
}

    public Command getAutonomousCommand() {
        // Replace with your autonomous command. For now return null (no-auto)
 // A simple auto routine that drives forward a specified distance, and then stops.
 
 
  final Command m_simpleAuto =
    apriltag_seen ;
  //new DriveDistance(AutoConstants.kAutoDriveDistanceInches, AutoConstants.kAutoDriveSpeed, m_robotDrive);

  // A complex auto routine that drives forward, drops a hatch, and then drives backward.
  //final Command m_complexAuto = new ComplexAuto(m_robotDrive, m_hatchSubsystem);

  try (// A chooser for autonomous commands
  SendableChooser<Command> m_chooser = new SendableChooser<>()) {
    // Add commands to the autonomous command chooser
    m_chooser.setDefaultOption("Simple Auto", m_simpleAuto);
  }
    //m_chooser.addOption("Complex Auto", m_complexAuto);
        return null;
    }
}
/*
 * package frc.robot;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.commands.DriveCommand;
import frc.robot.joysticks.DriverJoysticks;
import edu.wpi.first.wpilibj2.command.InstantCommand;

public class RobotContainer {

    private final SwerveDriveSubsystem swerve = new SwerveDriveSubsystem();
    private final DriverJoysticks driverJoysticks = new DriverJoysticks();
    private final DriveCommand driveCommand = new DriveCommand(swerve, driverJoysticks);

    public RobotContainer() {
        configureBindings();
        swerve.setDefaultCommand(driveCommand);
    }

    private void configureBindings() {
        var driver = new Joystick(0);

        new JoystickButton(driver, 1)
            .onTrue(new InstantCommand(swerve::zeroGyro));

        new JoystickButton(driver, 2)
            .onTrue(new InstantCommand(driveCommand::toggleFieldRelative));
    }
 * 
 */