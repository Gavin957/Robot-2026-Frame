
package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeSubsystem extends SubsystemBase {

    
     // e.g. left / main
    private static final int kShooterMotor2ID = 2; // e.g. right / helper
    private static final int kIntakeMotor3ID = 3;
    private final TalonFX IntakeMotor1;
    private final TalonFX IntakeMotor2;

    public IntakeSubsystem() {
        IntakeMotor1 = new TalonFX(kIntakeMotor3ID);
        IntakeMotor2 = new TalonFX(kShooterMotor2ID);

        // === Motor 1 config ===
        TalonFXConfiguration cfg1 = new TalonFXConfiguration();
        cfg1.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        // Pick the direction you want "positive" to spin
        cfg1.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        // or:
        // cfg1.MotorOutput.Inverted = InvertedValue.CounterClockwise;

        IntakeMotor1.getConfigurator().apply(cfg1);

        // === Motor 2 config ===
        TalonFXConfiguration cfg2 = new TalonFXConfiguration();
        cfg2.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        // Start with the SAME direction as motor 1:
        cfg2.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        // If this motor spins opposite from the first one,
        // change this to CounterClockwise.

        IntakeMotor2.getConfigurator().apply(cfg2);
    }

    /* 
     * Run both shooter motors at the same percent output.
     * @param percent 0.0 to 1.0 (or -1.0 to 1.0 if you ever want reverse)
     */
    public void setPercent(double percent) {
        IntakeMotor1.set(percent);
        IntakeMotor2.set(percent);
    }

    // Stop both shooter motors. 
    public void stop() {
        setPercent(0.0);
    }
}  