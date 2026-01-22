package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeSubsystem;

public class RunIntakeCommand extends Command {

    private final IntakeSubsystem Intake;
    private final double percentOutput;

    /**
     * @param intake Intake subsystem
     * @param percentOutput Shooter power from 0.0 to 1.0 (e.g. 0.8 for 80%)
     */
    public RunIntakeCommand(IntakeSubsystem Intake, double percentOutput) {
        this.Intake = Intake;
        this.percentOutput = percentOutput;

        addRequirements(Intake);
    }

    @Override
    public void initialize() {
        Intake.setPercent(percentOutput);
    }

    @Override
    public void end(boolean interrupted) {
        Intake.stop();
    }

    @Override
    public boolean isFinished() {
        // This is intended to be bound to a button "while held",
        // so we never finish on our own.
        return false;
    }
}
