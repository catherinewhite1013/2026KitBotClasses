package frc.robot.commands;

import static frc.robot.Constants.DriveConstants.*;

import java.util.Optional;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CANDriveSubsystem;

public class Aiming extends Command{
    private final CANDriveSubsystem driveSubsystem; 
    private final PIDController pidController;

    private Rotation2d targetAngle;   
    private static double currentAngle;
    private static Translation2d toTarget;
    private static Translation2d hubPosition;

    Optional<Alliance> alliance = DriverStation.getAlliance();

    public Aiming(CANDriveSubsystem driveSubsystem){
        this.driveSubsystem = driveSubsystem;
        pidController = new PIDController(kP, kI, kD);
        pidController.enableContinuousInput(-180, 180);
        pidController.setTolerance(2);

        addRequirements(driveSubsystem);
    }



    @Override
    public void initialize(){
        if (alliance.get() != Alliance.Red){
            hubPosition = kBuleHubLocation;
            SmartDashboard.putBoolean("isbluehub", true);
        }else{
            hubPosition = kRedHubLocation;
            SmartDashboard.putBoolean("isbluehub", false);
        }
    }

    @Override
    public void execute(){
        Pose2d robotPose2d = driveSubsystem.getPose();

        if (alliance.get() != Alliance.Red){
            toTarget = hubPosition.minus(robotPose2d.getTranslation());
        }else{
            toTarget = hubPosition.minus(robotPose2d.getTranslation());
        }
        
        targetAngle = toTarget.getAngle();

        currentAngle = driveSubsystem.getHeading();
        double output = pidController.calculate(targetAngle.getDegrees()-currentAngle%360+180);
        
        driveSubsystem.driveTank(-output, output);

        SmartDashboard.putNumber("deltaAngle", targetAngle.getDegrees()-currentAngle%360+180);
        SmartDashboard.putNumber("output", output);
    }

    @Override
    public boolean isFinished(){
        return pidController.atSetpoint();
    }

    @Override
    public void end(boolean interrupted){
        driveSubsystem.driveTank(0, 0);
    }
}
