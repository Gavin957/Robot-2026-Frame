

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
/**
 * Simple Limelight helper
 *
 * Usage:
 *   Limelight limelight = new Limelight("limelight");
 *   if (limelight.hasTarget()) { double tx = limelight.getTX(); }
 */
public class Limelight {
    private final NetworkTable table;

    public Limelight() {
        this("limelight");
    }

    public Limelight(String tableName) {
        table = NetworkTableInstance.getDefault().getTable(tableName);
    }

    /** horizontal offset (degrees) */
    public double getTX() {
        return table.getEntry("tx").getDouble(0.0);
    }

    /** vertical offset (degrees) */
    public double getTY() {
        return table.getEntry("ty").getDouble(0.0);
    }

    /** target area (0-100) */
    public double getTA() {
        return table.getEntry("ta").getDouble(0.0);
    }

    /** tv = whether target is visible (0 or 1) */
    public boolean hasTarget() {
        return table.getEntry("tv").getDouble(0.0) == 1.0;
    }

    /** set limelight pipeline */
    public void setPipeline(int pipeline) {
        table.getEntry("pipeline").setNumber(pipeline);
    }

    /** LED mode: 0 pipeline, 1 off, 2 blink, 3 on */
    public void setLEDMode(int mode) {
        table.getEntry("ledMode").setNumber(mode);
    }

    /**
     * Estimate distance to target using camera pitch and target height.
     * Provide cameraMountAngleDeg and cameraHeightMeters, targetHeightMeters.
     * Returns distance in meters (horizontal distance).
     */
    public double getDistanceMeters(double cameraMountAngleDeg, double cameraHeightMeters, double targetHeightMeters) {
        double ty = getTY();
        double angleToTargetDeg = cameraMountAngleDeg + ty;
        double angleToTargetRad = Math.toRadians(angleToTargetDeg);
        double heightDiff = targetHeightMeters - cameraHeightMeters;
        if (Math.tan(angleToTargetRad) == 0) return Double.POSITIVE_INFINITY;
        return heightDiff / Math.tan(angleToTargetRad);
    }
}











/*import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.kinematics.ChassisSpeeds;


public class Limelight {
    private final SwerveDrivetrain drivetrain;
    private final Limelight limelight;

    private final PIDController strafeController = new PIDController(0.05, 0, 0);
    private final PIDController forwardController = new PIDController(0.05, 0, 0);
    private final PIDController rotationController = new PIDController(0.02, 0, 0);

    public Limelight(SwerveDrivetrain drivetrain, Limelight limelight) {
        this.drivetrain = drivetrain;
        this.limelight = limelight;

        // Optional: continuous input if dealing with angles
        rotationController.enableContinuousInput(-180, 180);
    }

    public void execute() {
        if (!limelight.hasTarget()) {
                    drivetrain.drive(new ChassisSpeeds(0, 0, 0));
                    return;
                }
        
                double tx = limelight.getTX();  // Horizontal offset (degrees)
                                double ty = limelight.getTY();  // Vertical offset (can proxy for distance)
                                                                
           // Control logic
           double xSpeed = -forwardController.calculate(ty, 0);  // Drive forward to target
           double ySpeed = -strafeController.calculate(tx, 0);   // Center horizontally
           double omega = rotationController.calculate(tx, 0);   // Optionally rotate to face target

           // Construct chassis speeds and drive
           ChassisSpeeds speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
               xSpeed, ySpeed, omega, drivetrain.getRotation2d()
           );

           drivetrain.drive(speeds);
            }}
                                     */