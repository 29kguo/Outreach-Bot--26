package frc.robot.subsystems.Drive;

import com.ctre.phoenix6.hardware.CANcoder;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;

public class Drive extends SubsystemBase{

private final Module[] m_modules = new Module[4]; // FL, FR, BL, BR

private ChassisSpeeds m_desiredChassisSpeeds = new ChassisSpeeds();
private ChassisSpeeds m_desiredAutoChassisSpeeds = null;

private Rotation2d m_desiredHeading = new Rotation2d();

private CANcoder m_driveCaNcoder;

private PIDController m_driveController =
      new PIDController(
          DriveConstants.kDriveToPointP.get(), DriveConstants.kDriveToPointI.get(), 0.0);

}