
/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.opmodes.autos;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import br.com.megazord7563.Robot;
import br.com.megazord7563.mechanisms.drive.Drive;

@Autonomous
public class ExampleAuto implements OpMode {
  private final Drive drive;

  public ExampleAuto(Robot robot) {
    this.drive = robot.drive;
  }

  @Override
  public void start() {
    Scheduler.getDefault().schedule(reblitzAuto());
  }

  private Command reblitzAuto() {
    return Command.noRequirements(co -> {

      // Reset odometry to the initial trajectory pose
      co.await(drive.getAutoFactory().resetOdometry("NewPath"));

      // Follow the trajectory
      co.await(drive.getAutoFactory().trajectoryCmd("NewPath"));

    }).named("Reblitz");
  }
}