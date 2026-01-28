package frc.robot;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.InstantCommand;

import frc.robot.commands.DriveCommand;
import frc.robot.joysticks.DriverJoysticks;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.IntakeSubsystem;
//import frc.robot.subsystems.RunIntakeCommand;
import frc.robot.subsystems.Drivetrain;

import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.commands.RunShooterCommand;

import frc.robot.subsystems.LiftSubsystem;
import frc.robot.commands.ManualLiftCommand;
import frc.robot.commands.RunIntakeCommand;

public class RobotContainer {

    // Subsystems
    private final Drivetrain drivetrain = new Drivetrain();
    private final DriverJoysticks driverJoysticks = new DriverJoysticks();
    private final ShooterSubsystem shooter = new ShooterSubsystem();
    private final LiftSubsystem lift = new LiftSubsystem();
    private final IntakeSubsystem Intake = new IntakeSubsystem();

    // Commands
    private final DriveCommand driveCommand = new DriveCommand(drivetrain, driverJoysticks);

    // Joysticks
    // Driver joystick(s) are already used inside DriverJoysticks on ports 0 and 1.
    // Here we just make a Joystick on port 0 for the gyro reset button.
    private final Joystick driverButtons = new Joystick(0);

    // Operator joystick for shooter button
    private final Joystick operator = new Joystick(3);
    //intake
    private final Joystick operator1 = new Joystick(2);
    // Operator stick for lift axis (Y axis = 1)
    private final Joystick operatorStick = new Joystick(2);



    
    public RobotContainer() {
        // Set up all the button bindings
        configureBindings();
            drivetrain.setDefaultCommand(driveCommand);
        
            // safe align
            try { drivetrain.alignModulesForward(); } catch (Exception e) { e.printStackTrace(); }
        
            lift.setDefaultCommand(new ManualLiftCommand(lift, operatorStick, 1));

            
        }
        
    

    private void configureBindings() {
        // Shooter: while holding button 1 on operator joystick, run shooter at full power
        new JoystickButton(operator, 1)
            .whileTrue(new RunShooterCommand(shooter, 1)); //shooter power

            new JoystickButton(operator1, 1)
            .whileTrue(new RunIntakeCommand(Intake, 1)); //Intake power

        // Driver: button 1 on driver joystick (port 0) zeros the gyro
        new JoystickButton(driverButtons, 1)
            .onTrue(new InstantCommand(drivetrain::zeroGyro));
    }
    public Drivetrain getDrivetrain() {
        return drivetrain;
    }
    

    public Command getAutonomousCommand() {
        // No autonomous for now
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