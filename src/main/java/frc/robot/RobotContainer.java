package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.commands.DriveCommands;
import frc.robot.oi.DriverControls;
import frc.robot.oi.DriverControlsPS5;
import frc.robot.subsystems.Drive.Drive;
import frc.robot.subsystems.Drive.GyroIOPigeon2;
import frc.robot.subsystems.Drive.GyroIOReplay;
import frc.robot.subsystems.Drive.ModuleIOReplay;
import frc.robot.subsystems.Drive.ModuleIOSim;
import frc.robot.subsystems.Drive.ModuleIOTalonFX;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Intake.Intake.IntakeState;
import frc.robot.subsystems.Intake.IntakeIOKraken;
import frc.robot.subsystems.Intake.IntakeIOReplay;
import frc.robot.subsystems.Intake.IntakeIOSim;
import frc.robot.subsystems.Shooter.Shooter;
import frc.robot.subsystems.Shooter.Shooter.ShooterState;
import frc.robot.subsystems.Shooter.ShooterIOKraken;
import frc.robot.subsystems.Shooter.ShooterIOReplay;
import frc.robot.subsystems.Shooter.ShooterIOSim;

public class RobotContainer {
  private Drive m_drive;
  private Intake m_intake;
  private Shooter m_shooter;
  private DriverControls m_controller;

  public RobotContainer() {
    configureSubsystems();
    configureCommands();
    configureControllers();
    configureButtonBindings();
  }

  private void configureSubsystems() {
    switch (Constants.kCurrentMode) {
      case REAL:
        m_drive =
            new Drive(
                new GyroIOPigeon2(true),
                new ModuleIOTalonFX(0), // front left
                new ModuleIOTalonFX(1), // front right
                new ModuleIOTalonFX(2), // back left
                new ModuleIOTalonFX(3)); // back right
        m_intake =
            new Intake(
                new IntakeIOKraken(Constants.Ports.kIntake, Constants.Ports.kMainCanivoreName));
        m_shooter =
            new Shooter(
                new ShooterIOKraken(
                    Constants.Ports.kShooter,
                    Constants.Ports.kShooterFollower,
                    Constants.Ports.kMainCanivoreName));
        break;

      case SIM:
        m_drive =
            new Drive(
                new GyroIOPigeon2(false) {},
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim());
        m_intake = new Intake(new IntakeIOSim());
        m_shooter = new Shooter(new ShooterIOSim());
        break;

      default:
        m_drive =
            new Drive(
                new GyroIOReplay(),
                new ModuleIOReplay(),
                new ModuleIOReplay(),
                new ModuleIOReplay(),
                new ModuleIOReplay());
        m_intake = new Intake(new IntakeIOReplay());
        m_shooter = new Shooter(new ShooterIOReplay());
        break;
    }

    RobotState.startInstance(m_intake, m_shooter);
  }

  private void configureButtonBindings() {
    m_drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            m_drive,
            () -> -0.5 * m_controller.getForward(),
            () -> -0.5 * m_controller.getStrafe(),
            () -> -0.5 * m_controller.getTurn(),
            // m_controller::getForward,
            // m_controller::getStrafe,
            // m_controller::getTurn,
            false));

    m_controller
        .intake()
        .onTrue(m_intake.runOnce(() -> m_intake.updateState(IntakeState.kIntaking)));
    m_controller.intake().onFalse(m_intake.runOnce(() -> m_intake.updateState(IntakeState.kIdle)));

    m_controller
        .shooter()
        .onTrue(m_shooter.runOnce(() -> m_shooter.updateState(ShooterState.kShooting)));
    m_controller
        .shooter()
        .onFalse(m_shooter.runOnce(() -> m_shooter.updateState(ShooterState.kIdle)));
    m_controller
        .zeroHeading()
        .onTrue(Commands.runOnce(() -> {
          boolean red = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
          m_drive.setPose(new Pose2d(m_drive.getPose().getTranslation(),
          Rotation2d.fromDegrees(red ? 180 : 0)));
        }).ignoringDisable(true));
  }

  private void configureControllers() {
    m_controller = new DriverControlsPS5(0);
  }

  private void configureCommands() {}
}
