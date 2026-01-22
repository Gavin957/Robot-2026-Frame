package frc.robot.commands;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.LiftSubsystem;

public class ManualLiftCommand extends Command {

    private final LiftSubsystem lift;
    private final Joystick joystick;
    private final int axis;

    /**
     * @param lift     The lift subsystem
     * @param joystick The joystick used to control the lift
     * @param axis     The axis index (e.g. 1 for Y axis)
     */
    public ManualLiftCommand(LiftSubsystem lift, Joystick joystick, int axis) {
        this.lift = lift;
        this.joystick = joystick;
        this.axis = axis;
        addRequirements(lift);
    }

    @Override
    public void execute() {
        // Read axis: typically -1 (full forward) to +1 (full back)
        double raw = joystick.getRawAxis(axis);

        // Optional: invert so pushing forward = lift up
        double liftCommand = -raw;

        // Optional: add small deadband
        if (Math.abs(liftCommand) < 0.05) {
            liftCommand = 0.0;
        }

        lift.setPercent(liftCommand);
    }

    @Override
    public void end(boolean interrupted) {
        lift.stop();
    }

    @Override
    public boolean isFinished() {
        // Default command, so never finishes on its own
        return false;
    }
}
