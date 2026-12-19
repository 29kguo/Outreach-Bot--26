package frc.robot.subsystems.Drive;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.Constants.DriveConstants;

/** One swerve module: owns a ModuleIO and turns setpoints into IO calls. */
public class Module {
  private final ModuleIO m_io;
  private final ModuleIO.ModuleIOInputs m_inputs = new ModuleIO.ModuleIOInputs();
  private final int m_index;

  private final Alert m_driveDisconnectedAlert;
  private final Alert m_turnDisconnectedAlert;
  private final Alert m_canCoderDisconnectedAlert;

  public Module(ModuleIO io, int index) {
    m_io = io;
    m_index = index;

    m_driveDisconnectedAlert =
        new Alert(String.format("Drive %d Disconnect", m_index), AlertType.kError);
    m_turnDisconnectedAlert =
        new Alert(String.format("Turn %d Disconnect", m_index), AlertType.kError);
    m_canCoderDisconnectedAlert =
        new Alert(String.format("Cancoder %d Disconnect", m_index), AlertType.kError);
  }

  /** Read the hardware. Call once per loop before anything else. */
  public void updateInputs() {
    m_io.updateInputs(m_inputs);
    // With AdvantageKit: Logger.processInputs("Drive/Module" + m_index, m_inputs);
  }

  public void periodic() {
    m_driveDisconnectedAlert.set(!m_inputs.driveMotorIsConnected);
    m_turnDisconnectedAlert.set(!m_inputs.turnMotorIsConnected);
    m_canCoderDisconnectedAlert.set(!m_inputs.turnEncoderIsConnected);
  }

  /** Runs the module with the specified setpoint state. */
  public void runSetpoint(SwerveModuleState state) {
    Rotation2d angle = getAngle();

    // Never turn more than 90 degrees: point backward and reverse the wheel instead.
    state.optimize(angle);
    // Slow the wheel while it is still pointing the wrong way (less scrubbing).
    state.cosineScale(angle);

    double speedRadPerSec = state.speedMetersPerSecond / DriveConstants.kWheelRadius;
    m_io.setDriveVelocity(speedRadPerSec);
    m_io.setTurnPosition(state.angle);
  }

  /** Disables all outputs to motors. */
  public void stop() {
    m_io.stop();
  }

  /** Returns the current turn angle of the module. */
  public Rotation2d getAngle() {
    return m_inputs.turnPosition;
  }

  /** Raw CANcoder angle in rotations (-0.5 to 0.5). Use this to calibrate offsets. */
  public double getEncoderRotations() {
    return m_inputs.turnAbsolutePosition.getRotations();
  }

  /** Returns the current drive position of the module in meters. */
  public double getPositionMeters() {
    return m_inputs.drivePositionRad * DriveConstants.kWheelRadius;
  }

  /** Returns the current drive velocity of the module in meters per second. */
  public double getVelocityMetersPerSec() {
    return m_inputs.driveVelocityRadPerSec * DriveConstants.kWheelRadius;
  }

  /** Returns the module position (turn angle and drive position). */
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(getPositionMeters(), getAngle());
  }

  /** Returns the module state (turn angle and drive velocity). */
  public SwerveModuleState getState() {
    return new SwerveModuleState(getVelocityMetersPerSec(), getAngle());
  }

  public int getIndex() {
    return m_index;
  }
}
