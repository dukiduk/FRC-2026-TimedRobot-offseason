// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import java.util.List;
import java.util.Set;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import com.limelightvision.Limelight;

import first.generated.FieldRegions;
import first.robot.Constants.*;
import first.robot.generated.TunerConstants;

import first.robot.subsystems.intake.Intake;
import first.robot.subsystems.intake.IntakeIOReal;
import first.robot.subsystems.intake.IntakeIOSim;

import first.robot.subsystems.swerve.CommandSwerveDrivetrain;
import first.robot.subsystems.vision.Vision;
import first.robot.util.RegionUtil;
import first.robot.util.telepathy.Pathmaster;
import yall.cameras.LimelightWrapper;

public class RobotContainer {
    private double speedLimiter = 0.7;

    private final CommandSwerveDrivetrain drivetrain;
    private final Intake intake;
    
    @SuppressWarnings("unused")
    private final Vision vision;

    private final Pathmaster monkeyDLuffy;

    private final CommandXboxController driverController = new CommandXboxController(0);
    @SuppressWarnings("unused")
    private final CommandXboxController operatorController = new CommandXboxController(1);


    public RobotContainer() {
        drivetrain = TunerConstants.createDrivetrain();
        vision = new Vision(
            drivetrain, 
            new LimelightWrapper(new Limelight("front thrusts"), VisionConstants.LIMELIGHT.withRobotToCamera(VisionConstants.kCameraPoseFront)),
            new LimelightWrapper(new Limelight("back shots"), VisionConstants.LIMELIGHT.withRobotToCamera(VisionConstants.kCameraPoseBack))
        );

        intake = new Intake(Constants.kMode == Mode.REAL ? new IntakeIOReal() : new IntakeIOSim());
        monkeyDLuffy = new Pathmaster(drivetrain, DriveConstants.kMaxSpeed, DriveConstants.kPathMaxLinearAcceleration, DriveConstants.kMaxAngularRate, DriveConstants.kPathMaxLinearAcceleration);
        
        // *Five shooting setpoints that form a semicircle around the hub
        for (int i = 1; i <= ShooterConstants.kShootingSetpoints.length; i++) {
            monkeyDLuffy.addWaypoint(i + ":Shooting", ShooterConstants.getShootingSetpoint(i));
        }

        // *Multi-Rotation Zones (trenches)
        monkeyDLuffy.addMultiRotationZone("Trenches", RegionUtil.fromRegionBool("Trenches"), List.of(Rotation2d.PI, Rotation2d.ZERO), true);

        FieldRegions.forEachOutline((name, points) -> Logger.recordOutput("Zones/" + name.substring(4), points));

        
        configureBindings();
    }

    private void configureBindings() { 
        drivetrain.setDefaultCommand(
            drivetrain.joystickDrive(
                () -> -driverController.getLeftY() * speedLimiter,
                () -> -driverController.getLeftX() * speedLimiter,
                () -> -driverController.getRightX() * speedLimiter
            )
        );

        driverController.leftTrigger().onTrue(
            new InstantCommand(
                () -> intake.setSetpoint(0),
                intake
            )
        );

        driverController.leftBumper().onTrue(
            new InstantCommand(
                () -> intake.setSetpoint(1),
                intake
            )
        );
        
        driverController.b().onTrue(Commands.defer(() -> 
            monkeyDLuffy.goToSelectedWaypoint(List.of(new Pose2d(8.27, 4.01, Rotation2d.ZERO)))
            ,Set.of(drivetrain))
        );

        driverController.y().onTrue(new InstantCommand(() -> monkeyDLuffy.selectNextWaypoint()));
    }

    public Command getAutonomousCommand() {
        return Commands.print("No autonomous command configured");
    }

    public CommandSwerveDrivetrain getDrivetrain() {
        return drivetrain;
    }

    public Pathmaster getPathmaster() {
        return monkeyDLuffy;
    }
}
