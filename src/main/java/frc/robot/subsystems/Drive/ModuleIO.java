package frc.robot.subsystems.Drive;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware layer for ONE swerve module. Module.java talks only to this interface, so the same
 * Module works with real motors (ModuleIOTalonFX) or, later, a simulation.
 */
public interface ModuleIO {
  @AutoLog
  public static class ModuleIOInputs {
  @AutoLog
  public static class ModuleIOInputs {
    public double drivePositionRad = 0.0;
    public double driveVelocityRadPerSec = 0.0;
    public double driveAppliedVolts = 0.0;
    public double driveCurrentAmps = 0.0;
    public boolean driveMotorIsConnected = false;

    public Rotation2d turnAbsolutePosition = new Rotation2d(); // straight from the CANcoder
    public Rotation2d turnPosition = new Rotation2d(); // what the turn loop is using
    public double turnVelocityRadPerSec = 0.0;
    public double turnAppliedVolts = 0.0;
    public double turnCurrentAmps = 0.0;
    public boolean turnMotorIsConnected = false;
    public boolean turnEncoderIsConnected = false;
  }

  /** Reads the hardware into the inputs object. */
  public default void updateInputs(ModuleIOInputs inputs) {}

  /** Wheel velocity setpoint in rad/s. Feedforward (kS/kV) lives in the Talon's Slot0. */
  public default void setDriveVelocity(double velocityRadPerSec) {}

  /** Module angle setpoint. */
  public default void setTurnPosition(Rotation2d position) {}

  /** Cut power to both motors. */
  public default void stop() {}
}
