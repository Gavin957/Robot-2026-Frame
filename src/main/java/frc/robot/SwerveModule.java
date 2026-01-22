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
import edu.wpi.first.math.MathUtil;

public class SwerveModule {

    private final TalonFX driveMotor;
    private final TalonFX turningMotor;
    private final CANcoder absoluteEncoder;

    private final PIDController drivePID;
    private final PIDController turnPID;

    private final SimpleMotorFeedforward driveFF;

    // Angle offset at startup (auto-zero)
    private final Rotation2d encoderOffset;

    public SwerveModule(int driveID, int turnID, int encoderID) {

        driveMotor = new TalonFX(driveID);
        turningMotor = new TalonFX(turnID);
        absoluteEncoder = new CANcoder(encoderID);

        driveMotor.setNeutralMode(NeutralModeValue.Brake);
        turningMotor.setNeutralMode(NeutralModeValue.Brake);

        // If a particular module drives backwards, we can handle that
        // later via TalonFXConfiguration (drive/steer inversion).

        // --- PID controllers ---
        drivePID = new PIDController(
            Constants.kDriveP, Constants.kDriveI, Constants.kDriveD
        );

        turnPID = new PIDController(
            Constants.kTurnP, Constants.kTurnI, Constants.kTurnD
        );
        // Let the angle wrap around at -pi..pi
        turnPID.enableContinuousInput(-Math.PI, Math.PI);

        // --- Feedforward for drive motor ---
        driveFF = new SimpleMotorFeedforward(0.2, 2.0);

        // --- AUTO-ZERO ENCODER OFFSET ---
        // CANcoder absolute position is reported in rotations (0–1).
        double absRotations = absoluteEncoder.getAbsolutePosition().getValueAsDouble();
        encoderOffset = Rotation2d.fromRotations(absRotations);
    }

    // Convert motor velocity (rot/s) into wheel m/s
    private double getWheelVelocityMPS() {
        double motorRPS = driveMotor.getVelocity().getValueAsDouble();
        return motorRPS
             * (2.0 * Math.PI * Constants.kWheelRadiusMeters)
             / Constants.kDriveGearRatio;
    }

    // Convert motor position (rotations) into wheel distance (m)
    private double getWheelPositionMeters() {
        double rotations = driveMotor.getPosition().getValueAsDouble();
        return rotations
             * (2.0 * Math.PI * Constants.kWheelRadiusMeters)
             / Constants.kDriveGearRatio;
    }

    // Current module angle, with startup offset subtracted
    private Rotation2d getModuleRotation() {
        double absRotations = absoluteEncoder.getAbsolutePosition().getValueAsDouble();
        Rotation2d rawAngle = Rotation2d.fromRotations(absRotations);

        // Subtract offset so the module's startup direction is "zero".
        // Rotation2d handles wraparound nicely (no weird 180° issues).
        return rawAngle.minus(encoderOffset);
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
        Rotation2d currentAngle = getModuleRotation();
    
        // If we're basically not moving, don't chase angle.
        if (Math.abs(desired.speedMetersPerSecond) < 0.01) {
            driveMotor.setVoltage(0.0);
            turningMotor.setVoltage(0.0);
            return;
        }
    
        // ---- Stable optimize (no WPILib optimize) ----
        // Find shortest angular error from current -> desired
        double angleError = MathUtil.angleModulus(desired.angle.getRadians() - currentAngle.getRadians());
    
        // If we'd need to rotate more than 90°, flip wheel direction and rotate desired by 180°
        if (Math.abs(angleError) > Math.PI / 2.0) {
            desired = new SwerveModuleState(
                -desired.speedMetersPerSecond,
                desired.angle.rotateBy(Rotation2d.fromDegrees(180))
            );
            // recompute error after flip
            angleError = MathUtil.angleModulus(desired.angle.getRadians() - currentAngle.getRadians());
        }
    
        // ---- Drive control ----
        double currentVel = getWheelVelocityMPS();
        double driveOutput = drivePID.calculate(currentVel, desired.speedMetersPerSecond);
        double feedforward = driveFF.calculate(desired.speedMetersPerSecond);
        driveMotor.setVoltage(driveOutput + feedforward);
    
        // ---- Turning control (wrap-safe) ----
        // Here we just do P on angle error. This is VERY stable.
        double turnVolts = Constants.kTurnP * angleError;
    
        // Optional clamp so it doesn't slam
        turnVolts = MathUtil.clamp(turnVolts, -4.0, 4.0);
    
        turningMotor.setVoltage(turnVolts);
    }
    
    
   
}







/*package frc.robot;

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

    // Store startup angle so we can subtract it later
    private final double encoderOffsetRadians;

    public SwerveModule(int driveID, int turnID, int encoderID) {

        driveMotor = new TalonFX(driveID);
        turningMotor = new TalonFX(turnID);
        absoluteEncoder = new CANcoder(encoderID);

        driveMotor.setNeutralMode(NeutralModeValue.Brake);
        turningMotor.setNeutralMode(NeutralModeValue.Brake);

        // todo if any module drives backwards, flip these per-module later:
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

        // AUTO-ZERO: whatever angle the module has at startup = "zero"
        double absPos = absoluteEncoder.getAbsolutePosition().getValueAsDouble(); // 0–1
        encoderOffsetRadians = absPos * 2.0 * Math.PI;
    }

    private double getWheelVelocityMPS() {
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
        double rawRadians =
            absoluteEncoder.getAbsolutePosition().getValueAsDouble() * 2.0 * Math.PI;

        // Subtract the angle at startup → local zero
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
}*/