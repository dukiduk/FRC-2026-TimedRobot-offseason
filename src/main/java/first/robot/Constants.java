// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.*;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;
import org.wpilib.driverstation.Alliance;
import org.wpilib.framework.RobotBase;

import org.littletonrobotics.junction.Logger;

import first.robot.generated.TunerConstants;
import first.robot.util.FieldUtil;
import yall.PoseEstimationMode;
import yall.VisionCameraConfig;
import yall.filter.VisionPoseFilter;
import yall.sim.CameraModel;
import yall.telemetry.TelemetryVerbosity;
import yall.telemetry.VisionTelemetryConfig;

// The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean constants.
// This class should not be used for any other purpose. All constants should be declared globally (i.e. public static).
// It is advised to statically import this class (or one of its inner classes) wherever the constants are needed, to reduce verbosity.

public final class Constants {

    // *Enum to switch b/w real, sim, and replay
    public static enum Mode {
        REAL,
        SIM,
        REPLAY
    }
    
    public static final Mode kMode = Logger.hasReplaySource() ? Mode.REPLAY : RobotBase.isReal() ? Mode.REAL : Mode.SIM;

    // *Drive constants
    public static class DriveConstants {

        public static final double kMaxSpeed = kMode == Mode.REAL ? TunerConstants.kSpeedAt12Volts.in(MetersPerSecond) : 100; // kSpeedAt12Volts desired top speed
        public static final double kMaxAngularRate = kMode == Mode.REAL ? RotationsPerSecond.of(.75).in(RadiansPerSecond) : 100; // 3/4 of a rotation per second max angular velocity

        // !High ceiling, calculated from claude given robot config. May need to be tuned on real robot.
        public static final double kPathMaxLinearAcceleration = 5;
        public static final double kPathMaxAngularAcceleration = 5;

        // Copied from 4915 Spartronics. Their Post Path Precise Alignment is far better than ours
        public static final Rotation2d kRotationTolerance = Rotation2d.fromDegrees(1.0);
        public static final Distance kPositionTolerance = Centimeter.of(1.0);
        public static final LinearVelocity kSpeedTolerance = MetersPerSecond.of(0.3);

        public static final Time kEndTriggerDebounce = Seconds.of(0.04);

        public static final String choreoKey = "choreo/";

    }

    // *Vision constants
    public static class VisionConstants {

        //Default config for our limelights
        public static final VisionCameraConfig LIMELIGHT = new VisionCameraConfig()
            .withCameraModel(CameraModel.LIMELIGHT_4)
            .withPipelineIndex(9)
            .withPoseEstimationMode(PoseEstimationMode.HEADING_ASSISTED)
            .withTelemetry(new VisionTelemetryConfig()
                .withVerbosity(TelemetryVerbosity.LOW)
                .withNetworkTables(true)
            )
            .withPoseFilter(new VisionPoseFilter()
                .withMaxAge(Seconds.of(0.5))
                .withMaxAmbiguity(0.6)
                .withFieldBounds(Centimeters.of(5))
                .withMaxTilt(Degrees.of(15))
                .withMaxTagDistance(Meters.of(4), Meters.of(6))
                .withMaxYawRate(RotationsPerSecond.of(0.5))
        );

        public static Transform3d kCameraPoseFront = new Transform3d(
            new Translation3d(0.25, -.072, 0.09),
            new Rotation3d(0, Math.toRadians(10), 0)
        );

        public static Transform3d kCameraPoseBack = new Transform3d(
            new Translation3d(0.25, -.072, 0.09),
            new Rotation3d(0, Math.toRadians(10), Math.PI)
        );
    }

    public static class FieldConstants {
        public static final Pose2d kRedHub = new Pose2d(11.901424, 4.024, Rotation2d.fromDegrees(0));
        public static final Pose2d kBlueHub = new Pose2d(4.611, 4.024, Rotation2d.fromDegrees(0));

        public static final double kFieldMaxX = 16.518;
        public static final double kFieldMaxY = 8.043;
    }

    // *pivot motorIDs are 21 and 22
    // // All distances are in rotations
    public static final class PivotConstants {
        public static final int kPivotLeftMotorCanId = 21;
        public static final int kPivotRightMotorCanId = 22;
        public static final double kPivotMotorPower = 0.1;

        public static final double kP = 1;
        public static final double kI = 0;
        public static final double kD = 0;

        public static final double kMaxVelocity = 1.0; // tune as needed
        public static final double kMaxAcceleration = 1.0; // tune as needed

        public static final double kSetpointA = 0.0;
        public static final double kSetpointB = 17;
        
        public static final double kUpPosition   = 0;
        public static final double kDownPosition = 0.5;
        public static final double kTolerance    = 0.05;

        public static final double kFreeSpeedRadsPerSec = 594.39;
        public static final double kStallCurrent = 30;
    }

    // *intake motorID is 23
    public static final class IntakeConstants {
        public static final int kIntakeMotorCanId = 23;
        public static final double kIntakeMotorPower = 0.4;
        public static final AngularVelocity kMaxVelocity = RadiansPerSecond.of(DCMotor.getNEO(1).freeSpeed);

        // We need to write a SysId to get these values
        public static final double kS = 0;
        public static final double kV = 12.0 / 604; // we might change this for the actual mechanism but for some reason in sim the flywheel is able to spin up to 604 rad/s at 12v
        public static final double kA = 0;

        // We can tune these
        public static final double kP = 0.0;
        public static final double kI = 0.0;
        public static final double kD = 0.0;

        public static final double kDt = 0.02; // tune as needed
        
        public static final MomentOfInertia kMOI = KilogramSquareMeters.of(.0001);
        public static final double gearing = 1.0;
    }

    // *shooter motorIDs are values of 30
    public static final class ShooterConstants {
        public static final int kShooterMotorCanId1 = 31;
        public static final int kShooterMotorCanId2 = 32;

        public static final int kKickerMotorCanId1 = 33;
        public static final int kKickerMotorCanId2 = 34;


        public static final double kKickerMotorPower = 0.59;
        

        // |Aimpose for testing setpoint pathing to shootinng
        // ?Facing toward blue hub at (4.611624, 4.024) from (2, 2)
        // ?Angle = atan2(2.024, 2.611624) ≈ 37.592°    
        public static final Pose2d[] kShootingSetpoints = {
            FieldUtil.facePose(new Pose2d(3.03, 0.75, Rotation2d.ZERO), FieldUtil.getHubPose(Alliance.BLUE)),
            FieldUtil.facePose(new Pose2d(2,    2,    Rotation2d.ZERO), FieldUtil.getHubPose(Alliance.BLUE)),
            FieldUtil.facePose(new Pose2d(1.6,  4,    Rotation2d.ZERO), FieldUtil.getHubPose(Alliance.BLUE)),
            FieldUtil.facePose(new Pose2d(2,    6,    Rotation2d.ZERO), FieldUtil.getHubPose(Alliance.BLUE)),
            FieldUtil.facePose(new Pose2d(3.03, 7.25, Rotation2d.ZERO), FieldUtil.getHubPose(Alliance.BLUE)),
        };

        public static void flipShootingSetpoints() {
            for (int i = 0; i < kShootingSetpoints.length; i++) {
                kShootingSetpoints[i] = FieldUtil.allianceRelativePose(kShootingSetpoints[i]);
            }
        }

        public static Pose2d getShootingSetpoint(int num) {
            return kShootingSetpoints[num - 1];
        }
    }

    // *climb motorIDs are values of 40
    public static final class ClimbConstants{
        public static final int kClimbMotorCanId = 41;
        public static final double kClimbSpeed = .1;
        public static final double kClimbMax = 15.0;
        private static final Pose2d kRedClimb = new Pose2d(14.94, 3.71, Rotation2d.fromDegrees(0));
        private static final Pose2d kBlueClimb = new Pose2d(1.6, 3.71, Rotation2d.fromDegrees(0));

        public static Pose2d getClimbPose(Alliance alliance) {
            return alliance == Alliance.RED ? kRedClimb : kBlueClimb;
        }
        
    }
}