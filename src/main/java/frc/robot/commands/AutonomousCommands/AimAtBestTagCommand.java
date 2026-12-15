// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.AutonomousCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.IGyro;
import frc.robot.subsystems.Vision.PhotonVisionServer;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AimAtBestTagCommand extends Command {
  PhotonVisionServer m_PhotonVisionServer;
  IGyro m_gyro;
  Drivetrain m_Drivetrain;
  /** Creates a new AimAtBestTagCommand. */
  public AimAtBestTagCommand(PhotonVisionServer photonVisionServer, IGyro gyro, Drivetrain drivetrain) {
    // Use addRequirements() here to declare subsystem dependencies.
    m_PhotonVisionServer = photonVisionServer;
    m_gyro = gyro;
    m_Drivetrain = drivetrain;
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
   System.out.println(" aim at best target command run A pressed ----");
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    var bestTarget = m_PhotonVisionServer.getBestTarget();
    if (bestTarget != null) {
        double yaw = bestTarget.getYaw();
        //turn left or right based on yaw value
        if (yaw < -2) {
            // System.out.println("Turn left by " + Math.abs(yaw) + " degrees.");
            m_Drivetrain.driveWithoutGyro(0, 0, -.10);
        } else if (yaw > 2) {
            // System.out.println("Turn right by " + yaw + " degrees.");
            m_Drivetrain.driveWithoutGyro(0, 0, .10);
        } else {
            // System.out.println("Target is centered.");
        }
    } else {
        // System.out.println("No target found.");
        
    }
    
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_Drivetrain.driveWithoutGyro(0, 0, 0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
