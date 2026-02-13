// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drivetrain;

import java.util.function.DoubleSupplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPLTVController;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveOdometry;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class DriveTrain extends SubsystemBase {
  private final double GEARING = 10.71;
  private final double WHEEL_CIRCUNFERENCE = 0.4787787204;
  private final double WHEELS_DISTANCE = 0.580;

  private SparkMax leftMaster = new SparkMax(2, MotorType.kBrushless);
  private SparkMax rightMaster = new SparkMax(1, MotorType.kBrushless);
  private SparkMax leftSlave = new SparkMax(3, MotorType.kBrushless);
  private SparkMax rightSlave = new SparkMax(4, MotorType.kBrushless);
  private SparkMaxConfig leftMasterConfig = new SparkMaxConfig();
  private SparkMaxConfig rightMasterConfig = new SparkMaxConfig();
  private SparkMaxConfig leftSlaveConfig = new SparkMaxConfig();
  private SparkMaxConfig rightSlaveConfig = new SparkMaxConfig();

  private AHRS gyro = new AHRS(NavXComType.kMXP_SPI);

  private DifferentialDriveOdometry odometry = new DifferentialDriveOdometry(
    new Rotation2d(),
    0,
    0
  );
  private DifferentialDriveKinematics driveKinematics = new DifferentialDriveKinematics(WHEELS_DISTANCE);

  private DifferentialDrive diffDrive = new DifferentialDrive(leftMaster, rightMaster);
  private SparkClosedLoopController leftClosedLoopController;
  private SparkClosedLoopController rightClosedLoopController;
  private RobotConfig config;

  /** Creates a new DriveTrain. */
  public DriveTrain() {
leftMasterConfig.smartCurrentLimit(60);
    leftMasterConfig.idleMode(IdleMode.kBrake);
    leftMasterConfig.disableFollowerMode();
    leftMasterConfig.inverted(false);
    leftMasterConfig.closedLoop.pid(0, 0, 0, ClosedLoopSlot.kSlot0).feedForward.sva(0.17, 2.73, 0.21, ClosedLoopSlot.kSlot0);
    leftMasterConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
    leftMasterConfig.encoder.positionConversionFactor(Math.PI * Units.inchesToMeters(6) / GEARING);
    leftMasterConfig.encoder.velocityConversionFactor(WHEEL_CIRCUNFERENCE / (60*GEARING));
    leftMaster.configure(
      leftMasterConfig,
      ResetMode.kNoResetSafeParameters,
      PersistMode.kPersistParameters
    );
    leftClosedLoopController = leftMaster.getClosedLoopController();

    rightMasterConfig.smartCurrentLimit(60);
    rightMasterConfig.idleMode(IdleMode.kBrake);
    rightMasterConfig.disableFollowerMode();
    rightMasterConfig.inverted(true);
    rightMasterConfig.closedLoop.pid(0, 0, 0, ClosedLoopSlot.kSlot0).feedForward.sva(0.17, 2.73, 0.21, ClosedLoopSlot.kSlot0);
    rightMasterConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
    rightMasterConfig.encoder.velocityConversionFactor(WHEEL_CIRCUNFERENCE / (60*GEARING));
    rightMasterConfig.encoder.positionConversionFactor(Math.PI * Units.inchesToMeters(6) / GEARING);
    rightMaster.configure(
      rightMasterConfig,
      ResetMode.kNoResetSafeParameters,
      PersistMode.kPersistParameters
    );
    rightClosedLoopController = rightMaster.getClosedLoopController();

    leftSlaveConfig.smartCurrentLimit(60);
    leftSlaveConfig.idleMode(IdleMode.kBrake);
    leftSlaveConfig.follow(leftMaster);
    leftSlaveConfig.inverted(false);
    leftSlave.configure(
      leftSlaveConfig,
      ResetMode.kNoResetSafeParameters,
      PersistMode.kPersistParameters
    );

    rightSlaveConfig.smartCurrentLimit(60);
    rightSlaveConfig.idleMode(IdleMode.kBrake);
    rightSlaveConfig.follow(rightMaster);
    rightSlaveConfig.inverted(false);
    rightSlave.configure(
      rightSlaveConfig,
      ResetMode.kNoResetSafeParameters,
      PersistMode.kPersistParameters
    );

    try{
      config = RobotConfig.fromGUISettings();
    }
    catch(Exception e){
      e.printStackTrace();
    }

    AutoBuilder.configure(
    this::getPose, 
    this::resetPose, 
    this::getRelativSpeeds, 
    (speeds,feedforwards) -> driveWithFeedAndPID(speeds),
    new PPLTVController(0.02), 
    config, 
    () ->{
    var alliance = DriverStation.getAlliance();
      if(alliance.isPresent()){
        return alliance.get() == DriverStation.Alliance.Red;
      }
      return false;
    },
    this);
  }

  /** 
   * Default command to control drivetrain
   * @param xSpeed robot's speed along the X axis
   * @param zRotation robot's rogotation rate along the Z axis
   * @return DriveTrain's drive command
   */
  public Command drive(DoubleSupplier xSpeed, DoubleSupplier zRotation) {
    return this.run(()-> {
      diffDrive.arcadeDrive(
        -xSpeed.getAsDouble(),
        -zRotation.getAsDouble()
      );
    });
  }

  /**
   * Drives the robot using feedfoward and PID control.
   * Converts chassis speeds into whel speeds and applies voltage.
   * @param chassisSpeeds
   */
  public void driveWithFeedAndPID(ChassisSpeeds chassisSpeeds){
    double leftOutput = driveKinematics.toWheelSpeeds(chassisSpeeds).leftMetersPerSecond;
    double rightOutput = driveKinematics.toWheelSpeeds(chassisSpeeds).rightMetersPerSecond;

    leftClosedLoopController.setSetpoint(leftOutput, ControlType.kVelocity);
    rightClosedLoopController.setSetpoint(rightOutput, ControlType.kVelocity);
  }

  /**
   * Reset the robot pose.
   * Rotation is set set to zero too. 
   */
  public void resetPose(Pose2d pose2d){
    odometry.resetPosition(getRotation2d(), getLeftEncoder(), getRightEncoder(), pose2d);
  }

  /**
   * Get the value of rotation in meters of the left encoder
   * @return rotaions in meters of left encoder
   */
  public double getLeftEncoder() {
    return leftMaster.getEncoder().getPosition();
  }
  
  /**
   * Get the value of rotation in meters of the right encoder
   * @return rotations in meters of right encoder
   */
  public double getRightEncoder() {
    return rightMaster.getEncoder().getPosition();
  }

  /**
   * Get the rotation 2d of the gyro
   * @return rotation 2d
   */
  public Rotation2d getRotation2d() {
    return gyro.getRotation2d();
  }

  /** 
   * Gets the robot relative speeds from wheel encoders.
   * @return Robot speeds
   */
  public ChassisSpeeds getRelativSpeeds(){
    return driveKinematics.toChassisSpeeds(new DifferentialDriveWheelSpeeds(leftMaster.getEncoder().getVelocity(), rightMaster.getEncoder().getVelocity()));
  }

  /** 
   * returns the current estimated pose of the robot on the field.
   * @return Current Pose2d
   */
  public Pose2d getPose(){
    return odometry.getPoseMeters();
  }
  
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}