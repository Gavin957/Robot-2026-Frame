
package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ShooterSubsystem extends SubsystemBase {

    
    private static final int kShooterMotor1ID = 1; // e.g. left / main temporary using for intake switch back to 1 after done testing
    private static final int kShooterMotor2ID = 2; // e.g. right / helper

    private final TalonFX shooterMotor1;
    private final TalonFX shooterMotor2;

    public ShooterSubsystem() {
        shooterMotor1 = new TalonFX(kShooterMotor1ID);
        shooterMotor2 = new TalonFX(kShooterMotor2ID);

        // === Motor 1 config ===
        TalonFXConfiguration cfg1 = new TalonFXConfiguration();
        cfg1.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        // Pick the direction you want "positive" to spin
        cfg1.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        // or:
        // cfg1.MotorOutput.Inverted = InvertedValue.CounterClockwise;

        shooterMotor1.getConfigurator().apply(cfg1);

        // === Motor 2 config ===
        TalonFXConfiguration cfg2 = new TalonFXConfiguration();
        cfg2.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        // Start with the SAME direction as motor 1:
        cfg2.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        // If this motor spins opposite from the first one,
        // change this to CounterClockwise.

        shooterMotor2.getConfigurator().apply(cfg2);
    }

    /* 
     * Run both shooter motors at the same percent output.
     * @param percent 0.0 to 1.0 (or -1.0 to 1.0 if you ever want reverse)
     */
    public void setPercent(double percent) {
        shooterMotor1.set(percent);
        shooterMotor2.set(percent);
    }

    // Stop both shooter motors. 
    public void stop() {
        setPercent(0.0);
    }
}  



/*  1 motor system
package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ShooterSubsystem extends SubsystemBase {

   
    private static final int kShooterMotorID = 1;
    private static final int kShooterMotor2ID = 2;
    private final TalonFX shooterMotor;

    public ShooterSubsystem() {
        shooterMotor = new TalonFX(kShooterMotorID);
         //shooterMotor2 = new TalonFX(shooterMotor);
        // For a shooter, coast is usually better so it spins down smoothly
        shooterMotor.setNeutralMode(NeutralModeValue.Coast);
       var config = new TalonFXConfiguration();
config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive; // or CounterClockwise
shooterMotor.getConfigurator().apply(config);
    }

    
    // * Run the shooter as a simple percent of full power.
    // * @param percent -1.0 to +1.0 (usually 0.0 to +1.0 for a shooter)
     
    public void setPercent(double percent) {
        // Convert percent (-1..1) to volts (-12..12)
        double volts = percent * 12.0;
        shooterMotor.setVoltage(volts);
    }

    // Convenience: stop the shooter. 
    public void stop() {
        shooterMotor.setVoltage(0.0);
    }
} */