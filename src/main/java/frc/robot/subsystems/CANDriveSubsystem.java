// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.DifferentialDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;
import frc.robot.LimelightHelpers;

import static frc.robot.Constants.DriveConstants.*;

public class CANDriveSubsystem extends SubsystemBase {
  private final SparkMax leftLeader = new SparkMax(LEFT_LEADER_ID, MotorType.kBrushless);
  private final SparkMax leftFollower = new SparkMax(LEFT_FOLLOWER_ID, MotorType.kBrushless);
  private final SparkMax rightLeader = new SparkMax(RIGHT_LEADER_ID, MotorType.kBrushless);
  private final SparkMax rightFollower = new SparkMax(RIGHT_FOLLOWER_ID, MotorType.kBrushless);
  private final RelativeEncoder leftRelativeEncoder = leftLeader.getEncoder();
  private final RelativeEncoder rightRelativeEncoder = rightLeader.getEncoder();

  private final DifferentialDrive drive;

  private static final AHRS gyro = new AHRS(NavXComType.kMXP_SPI);
  public static double heading;
  private final Field2d field = new Field2d();
  private final DifferentialDriveKinematics kinematics = new DifferentialDriveKinematics(DriveConstants.kWheelWidth);

  private final DifferentialDrivePoseEstimator poseEstimator;

  private static boolean isInRange = false;

  public CANDriveSubsystem() {

    new Thread(() -> {
      try {
        Thread.sleep(1000);
        zeroHeading();
      } catch (Exception e) {
        e.printStackTrace();
      }
    }).start();

    SmartDashboard.putData("field", field);

    poseEstimator = new DifferentialDrivePoseEstimator(
        K_DIFFERENTIAL_DRIVE_KINEMATICS,
        getOdometryAngle(),
        getLeftDistanceMeters(),
        getRightDistanceMeters(),
        new Pose2d(),
        VecBuilder.fill(0.05, 0.05, Units.degreesToRadians(5)),
        VecBuilder.fill(0.5, 0.5, Units.degreesToRadians(30)));

    // set up differential drive class
    drive = new DifferentialDrive(leftLeader, rightLeader);

    // Set can timeout. Because this project only sets parameters once on
    // construction, the timeout can be long without blocking robot operation. Code
    // which sets or gets parameters during operation may need a shorter timeout.
    leftLeader.setCANTimeout(250);
    rightLeader.setCANTimeout(250);
    leftFollower.setCANTimeout(250);
    rightFollower.setCANTimeout(250);

    // Create the configuration to apply to motors. Voltage compensation
    // helps the robot perform more similarly on different
    // battery voltages (at the cost of a little bit of top speed on a fully charged
    // battery). The current limit helps prevent tripping
    // breakers.
    SparkMaxConfig config = new SparkMaxConfig();
    config.voltageCompensation(12);
    config.smartCurrentLimit(DRIVE_MOTOR_CURRENT_LIMIT);

    // Set configuration to follow each leader and then apply it to corresponding
    // follower. Resetting in case a new controller is swapped
    // in and persisting in case of a controller reset due to breaker trip
    config.follow(leftLeader);
    leftFollower.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    config.follow(rightLeader);
    rightFollower.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // Remove following, then apply config to right leader
    config.disableFollowerMode();
    rightLeader.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    // Set config to inverted and then apply to left leader. Set Left side inverted
    // so that postive values drive both sides forward
    config.inverted(true);
    leftLeader.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }


  @Override
  public void periodic() {
    
    updateOdometry();

    SmartDashboard.putNumber("odometryx", getPoseX());
    SmartDashboard.putNumber("odometryY", getPoseY());
    SmartDashboard.putNumber("heading", getHeading());
    SmartDashboard.putNumber("Left Encoder", getLeftDistanceMeters());
    SmartDashboard.putNumber("Right Encoder", getRightDistanceMeters());
    field.setRobotPose(getPose());
    Pose2d robotPose2d = getPose();
    double distant = robotPose2d.getTranslation().getDistance(kBuleHubLocation);

    if (distant <= kSHOOT_DISTANT) {
      isInRange = true;
    } else {
      isInRange = false;
    }
    SmartDashboard.putBoolean("isInRange", isInRange);
    SmartDashboard.putNumber("distant", distant);
  }

  // ------------------gyro---------------------

  public void zeroHeading() {
    gyro.reset();
    heading = getHeading();
  }

  public void resetPose(Pose2d pose) {
    poseEstimator.resetPosition(getOdometryAngle(), getLeftDistanceMeters(), getRightDistanceMeters(), pose);
  }

  public double getHeading() {
    return -gyro.getAngle();
  }

  public double getLeftDistanceMeters() {
    return -leftRelativeEncoder.getPosition() * DriveConstants.kWheelDiameterInMeters * Math.PI
        * DriveConstants.kGearboxRatio;
  }

  public double getRightDistanceMeters() {
    return -rightRelativeEncoder.getPosition() * DriveConstants.kWheelDiameterInMeters * Math.PI
        * DriveConstants.kGearboxRatio;
  }

  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public double getPoseX() {
    return poseEstimator.getEstimatedPosition().getX();
  }

  public double getPoseY() {
    return poseEstimator.getEstimatedPosition().getY();
  }

  public Rotation2d getOdometryAngle() {
    double angle = getHeading();
    return Rotation2d.fromDegrees(angle);
  }

  public ChassisSpeeds getRobotRelativeSpeeds() {
    double leftVelocity = leftRelativeEncoder.getVelocity() * DriveConstants.kWheelDiameterInMeters * Math.PI
        * DriveConstants.kGearboxRatio / 60;
    double rightVelocity = rightRelativeEncoder.getVelocity() * DriveConstants.kWheelDiameterInMeters * Math.PI
        * DriveConstants.kGearboxRatio / 60;

    DifferentialDriveWheelSpeeds wheelSpeeds = new DifferentialDriveWheelSpeeds(leftVelocity, rightVelocity);
    return kinematics.toChassisSpeeds(wheelSpeeds);
  }

  //----------------drive----------------

  public void driveTank(double leftSpeed, double rightSpeed) {
    drive.tankDrive(leftSpeed, rightSpeed);
  }

    public void driveArcade(double xSpeed, double zRotation) {
    drive.arcadeDrive(xSpeed, zRotation);
  }
  
  //----------------vision---------------

  public void updateOdometry() {
    poseEstimator.update(getOdometryAngle(), getLeftDistanceMeters(),
        getRightDistanceMeters());

    boolean doRejectUpdate = false;

    LimelightHelpers.SetRobotOrientation("limelight",
     poseEstimator.getEstimatedPosition().getRotation().getDegrees(),
        0, 0, 0, 0, 0);

    LimelightHelpers.PoseEstimate mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight");

    if (Math.abs(getHeading()) >= 720 || mt2.tagCount <= 1) {
      doRejectUpdate = true;
    }
    if (!doRejectUpdate) {
      poseEstimator.addVisionMeasurement(mt2.pose, mt2.timestampSeconds);
    }
  }

}
