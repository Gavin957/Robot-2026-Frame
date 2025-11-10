import edu.wpi.first.wpilibj.Timer;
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
                                     