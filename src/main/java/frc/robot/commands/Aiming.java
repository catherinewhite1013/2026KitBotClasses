package frc.robot.commands;

import static frc.robot.Constants.DriveConstants.*;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CANDriveSubsystem;

public class Aiming extends Command{
    private final CANDriveSubsystem driveSubsystem;
    private Rotation2d targetAngle;
    private final PIDController pidController;
    private static double currentAngle;

    public Aiming(CANDriveSubsystem driveSubsystem){
        this.driveSubsystem = driveSubsystem;
        pidController = new PIDController(kP, kI, kD);
        pidController.enableContinuousInput(-180, 180);
        pidController.setTolerance(2);

        addRequirements(driveSubsystem);
    }
    
    @Override
    public void execute(){
        Pose2d robotPose2d = driveSubsystem.getPose();
        Translation2d toTarget = kBuleHubLocation.minus(robotPose2d.getTranslation());
        targetAngle = toTarget.getAngle();

        currentAngle = driveSubsystem.getHeading();
        double output = pidController.calculate(currentAngle, targetAngle.getDegrees());
        
        driveSubsystem.driveTank(output, -output);

        SmartDashboard.putNumber("targetAngle", targetAngle.getDegrees());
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
