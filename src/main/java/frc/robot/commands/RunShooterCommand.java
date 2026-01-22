package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ShooterSubsystem;

public class RunShooterCommand extends Command {

    private final ShooterSubsystem shooter;
    private final double percentOutput;

    /**
     * @param shooter Shooter subsystem
     * @param percentOutput Shooter power from 0.0 to 1.0 (e.g. 0.8 for 80%)
     */
    public RunShooterCommand(ShooterSubsystem shooter, double percentOutput) {
        this.shooter = shooter;
        this.percentOutput = percentOutput;

        addRequirements(shooter);
    }

    @Override
    public void initialize() {
        shooter.setPercent(percentOutput);
    }

    @Override
    public void end(boolean interrupted) {
        shooter.stop();
    }

    @Override
    public boolean isFinished() {
        // This is intended to be bound to a button "while held",
        // so we never finish on our own.
        return false;
    }
}
