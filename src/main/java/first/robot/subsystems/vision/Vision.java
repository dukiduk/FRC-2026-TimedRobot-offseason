package first.robot.subsystems.vision;

import static org.wpilib.units.Units.Meters;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.units.measure.AngularVelocity;

import com.ctre.phoenix6.StatusSignal;

import first.robot.Constants.VisionConstants;
import first.robot.subsystems.swerve.CommandSwerveDrivetrain;
import yall.VisionCamera;
import yall.VisionSystem;

public class Vision extends SubsystemBase{

    private VisionSystem system;
    private CommandSwerveDrivetrain drivetrain;
    private StatusSignal<AngularVelocity> angVelSupplier;

    public Vision(CommandSwerveDrivetrain drivetrain, VisionCamera... cameras) {
        this.system = new VisionSystem(cameras);
        //had to split it like this to avoid compiler warning
        this.system = system
        .withDisconnectDebounce(VisionSystem.DEFAULT_DISCONNECT_DEBOUNCE)
        .withDisconnectAlerts(true);

        this.drivetrain = drivetrain;
        this.angVelSupplier = drivetrain.getPigeon2().getAngularVelocityZWorld();

        for (VisionCamera camera : cameras) {
            camera.getConfig().withPoseFilter(
                VisionConstants.LIMELIGHT.getPoseFilter().withMaxDistanceFromPose(
                    () -> drivetrain.getState().Pose, 
                    Meters.of(1.5)
                ));
        }
    }


    @Override
    public void periodic() {
        system.setRobotOrientation(drivetrain.getRotation3d(), angVelSupplier.getValue());
        system.update();
        system.forEachEstimatedPose(
            (pe) -> drivetrain.addVisionMeasurement(
                pe.pose().toPose2d(), 
                pe.timestampSeconds(),
                pe.stdDevs()
            )
        );
    }

    @Override
    public void simulationPeriodic() {
        system.updateSimulation(drivetrain.getState().Pose);
    }
}


