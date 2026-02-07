// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean constants. This class should not be used for any other
 * purpose. All constants should be declared globally (i.e. public static). Do
 * not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static final class DriveConstants {
    // Motor controller IDs for drivetrain motors
    public static final int LEFT_LEADER_ID = 3;
    public static final int LEFT_FOLLOWER_ID = 4;
    public static final int RIGHT_LEADER_ID = 2;
    public static final int RIGHT_FOLLOWER_ID = 1;

    // Current limit for drivetrain motors. 60A is a reasonable maximum to reduce
    // likelihood of tripping breakers or damaging CIM motors
    public static final int DRIVE_MOTOR_CURRENT_LIMIT = 60;

    public static final double kWheelWidth = 54.7; //cm
    public static final double kGearboxRatio = 1.0/8.46;
    public static final double kWheelDiameterInMeters = Units.inchesToMeters(6);

    public static final double kP = 0.018;
    public static final double kI = 0;
    public static final double kD = 0.0006;
    public static final Translation2d kBuleHubLocation = new Translation2d(4.6116, 4.021);
    public static final Translation2d kRedHubLocation = new Translation2d(12.9364, 4.021);
    public static final double kSHOOT_DISTANT = 1;  //meter

    public static final DifferentialDriveKinematics K_DIFFERENTIAL_DRIVE_KINEMATICS = 
                        new DifferentialDriveKinematics(0.545); //meter
  }

  public static final class FuelConstants {
    // Motor controller IDs for Fuel Mechanism motors
    public static final int FEEDER_MOTOR_ID = 6;
    public static final int INTAKE_LAUNCHER_MOTOR_ID = 5;

    // Current limit and nominal voltage for fuel mechanism motors.
    public static final int FEEDER_MOTOR_CURRENT_LIMIT = 60;
    public static final int LAUNCHER_MOTOR_CURRENT_LIMIT = 60;

    // Voltage values for various fuel operations. These values may need to be tuned
    // based on exact robot construction.
    // See the Software Guide for tuning information
    public static final double INTAKING_FEEDER_VOLTAGE = -0.5;
    public static final double INTAKING_INTAKE_VOLTAGE = 0.5;
    public static final double LAUNCHING_FEEDER_VOLTAGE = 0.75;
    public static final double LAUNCHING_LAUNCHER_VOLTAGE = 0.9;
    public static final double SPIN_UP_FEEDER_VOLTAGE = -0.5;
    public static final double SPIN_UP_SECONDS = 0.5;
  }

  public static final class OperatorConstants {
    // Port constants for driver and operator controllers. These should match the
    // values in the Joystick tab of the Driver Station software
    public static final int DRIVER_CONTROLLER_PORT = 0;
    public static final int OPERATOR_CONTROLLER_PORT = 0;

    // This value is multiplied by the joystick value when rotating the robot to
    // help avoid turning too fast and beign difficult to control
    public static final double DRIVE_SCALING = .7;
    public static final double ROTATION_SCALING = .5;
  }
}
