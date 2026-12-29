package frc.robot.subsystems.Intake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Robot;
import java.util.HashMap;
import java.util.Map;
import org.littletonrobotics.junction.Logger;

public class Intake extends SubsystemBase {
  private IntakeIO m_io;
  private frc.robot.util.SubsystemProfiles<IntakeState> m_profiles;
  public final IntakeInputsAutoLogged m_inputs = new IntakeInputsAutoLogged();

  public static enum IntakeState {
    kIdle,
    kIntaking,
  }

  public Intake(IntakeIO intakeIO) {
    m_io = intakeIO;
    Map<IntakeState, Runnable> periodicHash = new HashMap<>();
    periodicHash.put(IntakeState.kIdle, this::idlePeriodic);
    periodicHash.put(IntakeState.kIntaking, this::spinningPeriodic);
    m_profiles = new frc.robot.util.SubsystemProfiles<>(periodicHash, IntakeState.kIdle);
    if (Robot.isReal()) {
      m_io.setPIDFF(
          0,
          IntakeConstants.kIntakeP.get(),
          IntakeConstants.kIntakeI.get(),
          IntakeConstants.kIntakeD.get(),
          IntakeConstants.kIntakeKV.get(),
          IntakeConstants.kIntakeKS.get());
    } else {
      m_io.setPIDFF(
          0,
          IntakeConstants.kIntakeSimP.get(),
          IntakeConstants.kIntakeSimI.get(),
          IntakeConstants.kIntakeSimD.get(),
          IntakeConstants.kIntakeSimKV.get(),
          IntakeConstants.kIntakeSimKS.get());
    }
  }

  @Override
  public void periodic() {
    m_io.updateInputs(m_inputs);
    m_profiles.getPeriodicFunctionTimed().run();
    // if (IntakeConstants.kIntakingVoltage.hasChanged(hashCode())){}

    Logger.processInputs("Intake", m_inputs);
    Logger.recordOutput("Intake/state", m_profiles.getCurrentProfile());
  }

  public void idlePeriodic() {
    m_io.setVelocity(IntakeConstants.kIdleVelocity.get());
  }

  public void spinningPeriodic() {
    m_io.setVelocity(IntakeConstants.kIntakingVelocity.get());
  }

  public void updateState(IntakeState state) {
    m_profiles.setCurrentProfile(state);
  }

  public IntakeState getCurrentState() {
    return m_profiles.getCurrentProfile();
  }
}
