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

    private HashMap<Integer, TagResult> tags = new HashMap<>();
    private HashMap<Integer, TagResult> bestTags = new HashMap<>();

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
        tags.clear();

        system.setRobotOrientation(drivetrain.getRotation3d(), angVelSupplier.getValue());
        system.update();

        for (VisionCamera camera : cameras) {
            camera.getLatestResult().ifPresent(result -> {
                for (VisionTarget tag : result.getAprilTags()) {
                    //Has a previous camera seen this tag before?
                    if (tags.contains(tag.fiducialId())) {
                        //Only put tag data if its more confident than the previous estimate
                        if (tag.ambiguity < tags.get(tag.fiducialId()).tag().ambiguity()) {
                            tags.put(tag.fiducialId(), new TagResult(tag, camera))
                        }
                    }

                    tags.put(tag.fiducialId(), new TagResult(tag, camera))
                }

                result.getBestTarget().ifPresent(target -> {
                    if (target.isAprilTag()) {
                        bestTags.put(target.fiducialId(), new TagResult(target, camera));
                    }
                }) 
            })
        }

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

    public double getYawDeg(int id) {
        if (!tags.contains(id)) return Optional.empty();

        return Optional.of(tags.get(id).tag().yawDegrees())
    }

    public Optional<Double> getPitchDeg(int id) {
        if (!tags.contains(id)) return Optional.empty();

        return Optional.of(tags.get(id).tag().pitchDegrees())
    }

    public Optional<Transform3d> getRobotToTarget(int id) {
        if (!tags.contains(id)) return Optional.empty();

        Transform3d robotToTarget = Transform3d.ZERO;

        tags.get(id).tag().cameraToTarget().ifPresent(cameraToTarget -> {
            Transform3d robotToCamera = tags.get(id).sourceCamera().getRobotTOCamera();
            robotToTarget = robotToCamera.plus(cameraToTarget);
        }
        );

        return robotToTarget;
    }

    //Since we have multiple cameras, knowing just the camera to target wont give us the exact robot to target
    //because robot to camera will be unknown. This way we can track what camera got what target
    public record TagResult(VisionTarget tag, VisionCamera sourceCamera) {}
}


