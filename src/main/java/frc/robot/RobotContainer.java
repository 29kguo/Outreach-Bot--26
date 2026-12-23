package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants.DriveConstants;
import frc.robot.oi.DriverControls;
import frc.robot.oi.DriverControlsXbox;
import frc.robot.subsystems.Drive.Drive;
import frc.robot.subsystems.Drive.GyroIO;
import frc.robot.subsystems.Drive.GyroIOPigeon2;
import frc.robot.subsystems.Drive.ModuleIO;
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
  private final Drive m_drive;
  private final Intake m_intake;
  private final Shooter m_shooter;
  private final DriverControls m_controller;

  public RobotContainer() {
    // Final fields have to be assigned in the constructor, so build into locals first.
    Drive drive;
    Intake intake;
    Shooter shooter;

    switch (Constants.kCurrentMode) {
      case REAL:
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(0), // front left
                new ModuleIOTalonFX(1), // front right
                new ModuleIOTalonFX(2), // back left
                new ModuleIOTalonFX(3)); // back right
        intake =
            new Intake(
                new IntakeIOKraken(Constants.Ports.kIntake, Constants.Ports.kMainCanivoreName));
        shooter =
            new Shooter(
                new ShooterIOKraken(
                    Constants.Ports.kShooter,
                    Constants.Ports.kShooterFollower,
                    Constants.ShooterConstants.kFollowerAlignment,
                    Constants.Ports.kMainCanivoreName));
        break;

      case SIM:
        drive =
            new Drive(
                new GyroIO() {}, // no physics gyro; heading stays at 0
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim());
        intake = new Intake(new IntakeIOSim());
        shooter = new Shooter(new ShooterIOSim());
        break;

      default: // PROTO / REPLAY: empty IO so nothing touches hardware
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        intake = new Intake(new IntakeIOReplay());
        shooter = new Shooter(new ShooterIOReplay());
        break;
    }

    m_drive = drive;
    m_intake = intake;
    m_shooter = shooter;
    m_controller = new DriverControlsXbox(0);

    RobotState.startInstance(m_intake, m_shooter);

    configureBindings();
  }

  private void configureBindings() {
    // Default command: runs whenever nothing else is using the drive.
    m_drive.setDefaultCommand(
        m_drive.run(
            () -> {
              // Joysticks report UP as negative, so flip. Field: +x away from driver, +y left.
              double x = -shape(m_controller.getMovement());
              double y = -shape(m_controller.getStrafe());
              double omega = -shape(m_controller.getRotation());

              m_drive.runFieldRelative(
                  new ChassisSpeeds(
                      x * DriveConstants.kMaxLinearSpeed,
                      y * DriveConstants.kMaxLinearSpeed,
                      omega * DriveConstants.kMaxAngularSpeed));
            }));

    // Press the zero button with the robot facing away from you to reset "forward".
    m_controller.zeroHeading().onTrue(m_drive.runOnce(m_drive::zeroHeading));

    // Intake and shooter run while their button is held (voltages live in Constants).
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
  }

  /** Deadband, then square (keeping the sign). */
  private static double shape(double input) {
    double value = MathUtil.applyDeadband(input, 0.1);
    return Math.copySign(value * value, value);
  }
}
