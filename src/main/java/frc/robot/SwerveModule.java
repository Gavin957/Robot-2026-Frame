//2026 

package frc.robot;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

public class SwerveModule {

    private final TalonFX driveMotor;
    private final TalonFX turningMotor;
    private final CANcoder turningEncoder;

    private final PIDController drivePID = new PIDController(1.0, 0, 0);
    private final PIDController turningPID = new PIDController(1.0, 0, 0);

    private final SimpleMotorFeedforward driveFF = new SimpleMotorFeedforward(0.2, 2.0);
    // private final SimpleMotorFeedforward turnFF  = new SimpleMotorFeedforward(0.1, 0.5);
    // robot-specific values — update later
    private static final double wheelRadiusMeters = 0.0508; // 2-inch radius = 4” wheel
    private static final double driveGearRatio = 5.36;      // example
    public SwerveModule(int driveID, int turnID, int encoderID) {

        driveMotor = new TalonFX(driveID);
        turningMotor = new TalonFX(turnID);
        turningEncoder = new CANcoder(encoderID);

        // Motors brake mode for stability
        driveMotor.setNeutralMode(NeutralModeValue.Brake);
        turningMotor.setNeutralMode(NeutralModeValue.Brake);

        // Allow continuous angle wrapping
        turningPID.enableContinuousInput(-Math.PI, Math.PI);
    }

    public SwerveModuleState getState() {

        double velocityMps = driveMotor.getVelocity().getValueAsDouble()
                * (wheelRadiusMeters * 2 * Math.PI)
                / driveGearRatio;

        Rotation2d angle = Rotation2d.fromRadians(
                turningEncoder.getAbsolutePosition().getValueAsDouble() * 2 * Math.PI
        );

        return new SwerveModuleState(velocityMps, angle);
    }

    public SwerveModulePosition getPosition() {

        double distanceMeters = driveMotor.getPosition().getValueAsDouble()
                * (wheelRadiusMeters * 2 * Math.PI)
                / driveGearRatio;

        Rotation2d angle = Rotation2d.fromRadians(
                turningEncoder.getAbsolutePosition().getValueAsDouble() * 2 * Math.PI
        );

        return new SwerveModulePosition(distanceMeters, angle);
    }

    public void setDesiredState(SwerveModuleState desired) {

        // optimize to minimize rotation > 90°
        //desired = SwerveModuleState.optimize(desired, getPosition().angle); ADD BACK JUST REMOVED AS IT WAS YELLOW

        // Drive control
        double currentVelocity = getState().speedMetersPerSecond;
        double driveOutput = drivePID.calculate(currentVelocity, desired.speedMetersPerSecond);
        double driveFeed = driveFF.calculate(desired.speedMetersPerSecond);
        driveMotor.setVoltage(driveOutput + driveFeed);

        // Turning control
        double currentAngle = getState().angle.getRadians();
        double turnOutput = turningPID.calculate(currentAngle, desired.angle.getRadians());
        turningMotor.setVoltage(turnOutput);
    }
}
