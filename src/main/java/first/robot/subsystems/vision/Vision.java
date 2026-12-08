package first.robot.subsystems.vision;

import static org.wpilib.units.Units.Meters;

import java.util.HashMap;
import java.util.Optional;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.AngularVelocity;

import com.ctre.phoenix6.StatusSignal;

import first.robot.Constants;
import first.robot.Constants.VisionConstants;
import first.robot.subsystems.swerve.CommandSwerveDrivetrain;
import yall.PoseEstimationMode;
import yall.VisionCamera;
import yall.VisionSystem;
import yall.results.VisionTarget;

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
                VisionConstants.LIMELIGHT.getPoseFilter().withMaxDistanceFromPose(() -> drivetrain.getState().Pose, Meters.of(1.5))
            ).withPoseEstimationMode(PoseEstimationMode.HEADING_ASSISTED);
        }
    }


    @Override
    public void periodic() {
        tags.clear();

        system.setRobotOrientation(Constants.kMode == Constants.Mode.REAL ? drivetrain.getRotation3d().toRotation2d() : drivetrain.getRotation(), angVelSupplier.getValue());
        system.update();

        for (VisionCamera camera : system.getCameras()) {
            camera.getLatestResult().ifPresent(result -> {
                for (VisionTarget tag : result.getAprilTags()) {
                    //Has a previous camera seen this tag before?
                    if (tags.containsKey(tag.fiducialId())) {
                        //Only put tag data if its more confident than the previous estimate
                        if (tag.ambiguity() < tags.get(tag.fiducialId()).tag().ambiguity()) {
                            tags.put(tag.fiducialId(), new TagResult(tag, camera));
                        }
                    }

                    tags.put(tag.fiducialId(), new TagResult(tag, camera));
                }

                result.getBestTarget().ifPresent(target -> {
                    if (target.isAprilTag()) {
                        bestTags.put(target.fiducialId(), new TagResult(target, camera));
                    }
                }); 
            });
        }
        
        if (Constants.kMode == Constants.Mode.REAL) {
            system.forEachEstimatedPose(
                (pe) -> drivetrain.addVisionMeasurement(
                    pe.pose().toPose2d(), 
                    pe.timestampSeconds(),
                    VecBuilder.fill(0.9, 0.9, Double.MAX_VALUE)
                )
            );
        }
    }

    @Override
    public void simulationPeriodic() {
        system.updateSimulation(drivetrain.getState().Pose);
    }

    public boolean hasTarget(int id) {
        return tags.containsKey(id);
    }

    public boolean hasTargets() {
        return !tags.isEmpty();
    }

    //Out of all best tags, which has lowest ambiguity?
    public Optional<VisionTarget> getBestTarget() {
        if (bestTags.isEmpty()) return Optional.empty();

        return Optional.of(bestTags.values().stream()
            .map(TagResult::tag)
            .min((a, b) -> Double.compare(a.ambiguity(), b.ambiguity()))
            .orElse(null));
    }

    public Optional<VisionTarget> getTag(int id) {
        if (!hasTarget(id)) return Optional.empty();

        return Optional.of(tags.get(id).tag());
    }

    // *All of these methods are based off robotToTarget, not cameraToTarget
    // *These are not the values directly from the camera

    public Optional<Transform3d> getRobotToTarget(int id) {
        if (!hasTarget(id)) return Optional.empty();

        TagResult trackedTag = tags.get(id);

        return trackedTag.tag().cameraToTarget().map(cameraToTarget -> {
            Transform3d robotToCamera = trackedTag.sourceCamera().getRobotToCamera();
            return robotToCamera.plus(cameraToTarget);
        });
    }

    public double getX(int id) {
        if (!hasTarget(id)) return -1.0;

        return getRobotToTarget(id).map(transform -> transform.getTranslation().getX()).orElse(-1.0);
    }

    public double getY(int id) {
        if (!hasTarget(id)) return -1.0;

        return getRobotToTarget(id).map(transform -> transform.getTranslation().getY()).orElse(-1.0);
    }

    public double getYawDeg(int id) {
        if (!hasTarget(id)) return 270.0;

        return getRobotToTarget(id).map(transform -> transform.getRotation().getZ() * 180 / Math.PI).orElse(270.0);
    }

    //maybe we might use pitch idk
    public double getPitchDeg(int id) {
        if (!hasTarget(id)) return 270.0;

        return getRobotToTarget(id).map(transform -> transform.getRotation().getY() * 180 / Math.PI).orElse(270.0);
    }

    public double getYawToPose(Pose2d targetPose) {
        if (targetPose == null) return -1.0;

        Pose2d robotPose = drivetrain.getState().Pose;

        double angleToTarget = Math.toDegrees(Math.atan2(
            targetPose.getY() - robotPose.getY(),
            targetPose.getX() - robotPose.getX()
        ));

        return MathUtil.angleModulus(
            angleToTarget - robotPose.getRotation().getDegrees()
        ) * 180 / Math.PI;
    }

    // |Distance to position
    public double getDistanceToPose(Pose2d targetPose) {
        if (targetPose == null) return -1.0;

        Pose2d robotPose = drivetrain.getState().Pose;
        return robotPose.getTranslation().getDistance(targetPose.getTranslation());
    }

    //Since we have multiple cameras, knowing just the camera to target wont give us the exact robot to target
    //because robot to camera will be unknown. TagResult lets us track what camera detected the target
    public record TagResult(VisionTarget tag, VisionCamera sourceCamera) {}
}