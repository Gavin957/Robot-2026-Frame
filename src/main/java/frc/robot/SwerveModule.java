package frc.robot;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.joysticks.Constants;

public class SwerveModule {

    private final TalonFX driveMotor;
    private final TalonFX turningMotor;
    private final CANcoder absoluteEncoder;

    private final PIDController drivePID;
    private final PIDController turnPID;

    private final SimpleMotorFeedforward driveFF;

    // NEW: we’ll store the “start angle” and subtract it later
    private final double encoderOffsetRadians;

    public SwerveModule(int driveID, int turnID, int encoderID) {

        driveMotor = new TalonFX(driveID);
        turningMotor = new TalonFX(turnID);
        absoluteEncoder = new CANcoder(encoderID);

        driveMotor.setNeutralMode(NeutralModeValue.Brake);
        turningMotor.setNeutralMode(NeutralModeValue.Brake);

        // If any modules drive “backwards”, flip them individually here later:
        // driveMotor.setInverted(true/false);
        // turningMotor.setInverted(true/false);

        // PID controllers
        drivePID = new PIDController(
            Constants.kDriveP, Constants.kDriveI, Constants.kDriveD
        );

        turnPID = new PIDController(
            Constants.kTurnP, Constants.kTurnI, Constants.kTurnD
        );
        turnPID.enableContinuousInput(-Math.PI, Math.PI);

        // Feedforward for drive motor
        driveFF = new SimpleMotorFeedforward(0.2, 2.0);

        // NEW: capture current absolute angle as this module’s zero
        double absPos = absoluteEncoder.getAbsolutePosition().getValueAsDouble(); // 0–1
        encoderOffsetRadians = absPos * 2.0 * Math.PI;
    }

    private double getWheelVelocityMPS() {
        // TalonFX velocity = rotor rotations per second
        double motorRPS = driveMotor.getVelocity().getValueAsDouble();
        return motorRPS
             * (2 * Math.PI * Constants.kWheelRadiusMeters)
             / Constants.kDriveGearRatio;
    }

    private double getWheelPositionMeters() {
        double rotations = driveMotor.getPosition().getValueAsDouble();
        return rotations
             * (2 * Math.PI * Constants.kWheelRadiusMeters)
             / Constants.kDriveGearRatio;
    }

    private Rotation2d getModuleRotation() {
        // CANcoder 0–1 → radians, then subtract our startup offset
        double rawRadians =
            absoluteEncoder.getAbsolutePosition().getValueAsDouble() * 2.0 * Math.PI;

        double angleRadians = rawRadians - encoderOffsetRadians;

        return Rotation2d.fromRadians(angleRadians);
    }

    public SwerveModuleState getState() {
        return new SwerveModuleState(
            getWheelVelocityMPS(),
            getModuleRotation()
        );
    }

    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(
            getWheelPositionMeters(),
            getModuleRotation()
        );
    }

    public void setDesiredState(SwerveModuleState desired) {
        SwerveModuleState optimized =
            SwerveModuleState.optimize(desired, getModuleRotation());

        // Drive control
        double currentVel = getWheelVelocityMPS();
        double driveOutput = drivePID.calculate(currentVel, optimized.speedMetersPerSecond);
        double feedforward = driveFF.calculate(optimized.speedMetersPerSecond);
        driveMotor.setVoltage(driveOutput + feedforward);

        // Turning control
        double currentAngle = getModuleRotation().getRadians();
        double turnOutput = turnPID.calculate(currentAngle, optimized.angle.getRadians());
        turningMotor.setVoltage(turnOutput);
    }
}
