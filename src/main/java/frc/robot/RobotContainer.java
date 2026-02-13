// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drivetrain.DriveTrain;

public class RobotContainer {
  private DriveTrain driveTrain = new DriveTrain();
  private Joystick driverJoystick = new Joystick(0);

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    driveTrain.setDefaultCommand(
      driveTrain.drive(
        driverJoystick::getY,
        driverJoystick::getZ
      )
    );
  }

  public Command getAutonomousCommand() {
    return new PathPlannerAuto("Example Auto");
  }
}
