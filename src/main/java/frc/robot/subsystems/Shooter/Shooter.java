package frc.robot.subsystems.Shooter;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Robot;
import java.util.HashMap;
import java.util.Map;
import org.littletonrobotics.junction.Logger;

public class Shooter extends SubsystemBase {
  private ShooterIO m_io;
  public final ShooterInputsAutoLogged m_inputs = new ShooterInputsAutoLogged();

  private frc.robot.util.SubsystemProfiles<ShooterState> m_profiles;

  public static enum ShooterState {
    kIdle,
    kShooting,
  }

  public Shooter(ShooterIO shooterIO) {
    m_io = shooterIO;

    Map<ShooterState, Runnable> periodicHash = new HashMap<>();
    periodicHash.put(ShooterState.kIdle, this::idlePeriodic);
    periodicHash.put(ShooterState.kShooting, this::spinningPeriodic);
    m_profiles = new frc.robot.util.SubsystemProfiles<>(periodicHash, ShooterState.kIdle);
    if (Robot.isReal()) {
      m_io.setPIDFF(
          0,
          ShooterConstants.kShooterP.get(),
          ShooterConstants.kShooterI.get(),
          ShooterConstants.kShooterD.get(),
          ShooterConstants.kShooterKV.get(),
          ShooterConstants.kShooterKS.get());
    } else {
      m_io.setPIDFF(
          0,
          ShooterConstants.kShooterSimP.get(),
          ShooterConstants.kShooterSimI.get(),
          ShooterConstants.kShooterSimD.get(),
          ShooterConstants.kShooterSimKV.get(),
          ShooterConstants.kShooterSimKS.get());
    }
  }

  @Override
  public void periodic() {
    m_io.updateInputs(m_inputs);
    m_profiles.getPeriodicFunctionTimed().run();

    Logger.processInputs("Shooter", m_inputs);
    Logger.recordOutput("Shooter/state", m_profiles.getCurrentProfile());
  }

  public void idlePeriodic() {
    m_io.setVelocity(ShooterConstants.kIdleVelocity.get());
  }

  public void spinningPeriodic() {
    m_io.setVelocity(ShooterConstants.kShootingVelocity.get());
  }

  public void updateState(ShooterState state) {
    m_profiles.setCurrentProfile(state);
  }

  public ShooterState getCurrentState() {
    return m_profiles.getCurrentProfile();
  }
}
