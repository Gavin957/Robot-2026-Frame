package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LiftSubsystem extends SubsystemBase {

    
    private static final int kLiftMotorLeftID  = 40;
    private static final int kLiftMotorRightID = 41;

    // Limit how fast the lift can move (0–1)
    public static final double kMaxLiftPercent = 0.5; //50%

    private final TalonFX leftMotor;
    private final TalonFX rightMotor;

    public LiftSubsystem() {
        leftMotor  = new TalonFX(kLiftMotorLeftID);
        rightMotor = new TalonFX(kLiftMotorRightID);

        // --- Left motor config ---
        TalonFXConfiguration leftCfg = new TalonFXConfiguration();
        leftCfg.MotorOutput.NeutralMode = NeutralModeValue.Brake; // hold when stopped
        leftCfg.MotorOutput.Inverted    = InvertedValue.CounterClockwise_Positive; // pick one direction as "up"
        leftMotor.getConfigurator().apply(leftCfg);

        // --- Right motor config ---
        TalonFXConfiguration rightCfg = new TalonFXConfiguration();
        rightCfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        // Because motors are on OPPOSITE sides, we invert the second one
        // so that a positive command moves both "up" mechanically.
        rightCfg.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        rightMotor.getConfigurator().apply(rightCfg);
    }

    /**
     * Set lift power, from -1.0 (down fast) to +1.0 (up fast).
     * This will be clamped to ±kMaxLiftPercent.
     */
    public void setPercent(double percent) {
        // Clamp to max allowed output
        double clipped = Math.max(-kMaxLiftPercent, Math.min(kMaxLiftPercent, percent));
        leftMotor.set(clipped);
        rightMotor.set(clipped);
    }

    /** Stop the lift. */
    public void stop() {
        setPercent(0.0);
    }
}
