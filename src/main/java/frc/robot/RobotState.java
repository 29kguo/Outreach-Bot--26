package frc.robot;

import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Intake.Intake.IntakeState;
import frc.robot.subsystems.Shooter.Shooter;
import frc.robot.subsystems.Shooter.Shooter.ShooterState;
import frc.robot.util.SubsystemProfiles;
import java.util.HashMap;
import org.littletonrobotics.junction.Logger;

public class RobotState {

  public enum RobotAction {
    kAutoDefault,
    kTeleopDefault,
    kIntaking,
    kShooting,
  }

  private SubsystemProfiles<RobotAction> m_profiles;
  private static RobotState m_instance;
  private Intake m_Intake;
  private Shooter m_Shooter;

  public RobotState(Intake m_Intake, Shooter m_Shooter) {

    HashMap<RobotAction, Runnable> hash = new HashMap<>();
    hash.put(RobotAction.kAutoDefault, () -> {});
    hash.put(RobotAction.kTeleopDefault, () -> {});
    hash.put(RobotAction.kIntaking, () -> {});
    hash.put(RobotAction.kShooting, () -> {});

    m_profiles = new SubsystemProfiles<>(hash, RobotAction.kTeleopDefault);
    this.m_Intake = m_Intake;
    this.m_Shooter = m_Shooter;
  }

  public void updateRobotState() {
    m_profiles.getPeriodicFunctionTimed().run();
    Logger.recordOutput("RobotAction", m_profiles.getCurrentProfile());
  }

  public void updateRobotAction(RobotAction action) {

    switch (action) {
      case kAutoDefault:
        break;
      case kTeleopDefault:
        m_Intake.updateState(IntakeState.kIdle);
        m_Shooter.updateState(ShooterState.kIdle);
        break;
      case kIntaking:
        m_Intake.updateState(IntakeState.kIntaking);
        m_Shooter.updateState(ShooterState.kShooting);
        break;
      case kShooting:
        m_Intake.updateState(IntakeState.kIntaking);
        m_Shooter.updateState(ShooterState.kShooting);
        break;
      default:
        break;
    }

    m_profiles.setCurrentProfile(action);
  }

  public static RobotState getInstance() {
    return m_instance;
  }

  public static RobotState startInstance(Intake m_Intake, Shooter m_Shooter) {
    if (m_instance == null) {
      m_instance = new RobotState(m_Intake, m_Shooter);
    }
    return m_instance;
  }

  public RobotAction getCurrAction() {
    return m_profiles.getCurrentProfile();
  }
}
