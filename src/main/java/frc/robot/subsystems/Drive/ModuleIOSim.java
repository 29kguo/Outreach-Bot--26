package frc.robot.subsystems.Drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants.DriveConstants;

/**
 * Physics simulation of one swerve module. Drop-in replacement for ModuleIOTalonFX: Module and
 * Drive cannot tell the difference.
 *
 * <p>It simulates a Kraken X60 on each axis and runs the same control math the real Talons run
 * (feedforward + PID on the drive, PID on the turn), using the same gains from DriveConstants.
 */
public class ModuleIOSim implements ModuleIO {
  private static final double kLoopPeriodSecs = 0.02;
  private static final double kRotationToRad = 2.0 * Math.PI;

  // Rough moment of inertias (kg*m^2) for the wheel assembly and the steering assembly.
  private static final double kDriveInertia = 0.025;
  private static final double kTurnInertia = 0.004;

  private static final DCMotor kDriveMotor = DCMotor.getKrakenX60(1);
  private static final DCMotor kTurnMotor = DCMotor.getKrakenX60(1);

  private final DCMotorSim m_driveSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(
              kDriveMotor, kDriveInertia, DriveConstants.kDriveGearRatio),
          kDriveMotor);
  private final DCMotorSim m_turnSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(
              kTurnMotor, kTurnInertia, DriveConstants.kTurnGearRatio),
          kTurnMotor);

  // The real turn gains are volts per ROTATION; the sim works in radians, so divide by 2 pi.
  private final PIDController m_drivePID =
      new PIDController(DriveConstants.kDriveKP.getAsDouble(), 0.0, 0.0);
  private final PIDController m_turnPID =
      new PIDController(
          DriveConstants.kTurnKP.getAsDouble() / kRotationToRad,
          0.0,
          DriveConstants.kTurnKD.getAsDouble() / kRotationToRad);

  private boolean m_driveClosedLoop = false;
  private boolean m_turnClosedLoop = false;
  private double m_driveSetpointRadPerSec = 0.0;
  private double m_driveAppliedVolts = 0.0;
  private double m_turnAppliedVolts = 0.0;

  public ModuleIOSim() {
    // Same as ContinuousWrap on the real turn Talon: take the short way around.
    m_turnPID.enableContinuousInput(-Math.PI, Math.PI);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    // Work out what voltage the "Talons" would apply.
    if (m_driveClosedLoop) {
      double ffVolts =
          DriveConstants.kDriveKS.getAsDouble() * Math.signum(m_driveSetpointRadPerSec)
              + DriveConstants.kDriveKV.getAsDouble() * m_driveSetpointRadPerSec;
      m_driveAppliedVolts =
          ffVolts
              + m_drivePID.calculate(
                  m_driveSim.getAngularVelocityRadPerSec(), m_driveSetpointRadPerSec);
    } else {
      m_drivePID.reset();
    }
    if (m_turnClosedLoop) {
      m_turnAppliedVolts = m_turnPID.calculate(m_turnSim.getAngularPositionRad());
    } else {
      m_turnPID.reset();
    }

    // Step the physics.
    m_driveSim.setInputVoltage(MathUtil.clamp(m_driveAppliedVolts, -12.0, 12.0));
    m_turnSim.setInputVoltage(MathUtil.clamp(m_turnAppliedVolts, -12.0, 12.0));
    m_driveSim.update(kLoopPeriodSecs);
    m_turnSim.update(kLoopPeriodSecs);

    // Report the results just like the real IO does.
    inputs.drivePositionRad = m_driveSim.getAngularPositionRad();
    inputs.driveVelocityRadPerSec = m_driveSim.getAngularVelocityRadPerSec();
    inputs.driveAppliedVolts = m_driveAppliedVolts;
    inputs.driveCurrentAmps = Math.abs(m_driveSim.getCurrentDrawAmps());
    inputs.driveMotorIsConnected = true;

    // The sim has no magnet offset, so the "absolute" encoder and the turn position are the same.
    inputs.turnAbsolutePosition = new Rotation2d(m_turnSim.getAngularPositionRad());
    inputs.turnPosition = new Rotation2d(m_turnSim.getAngularPositionRad());
    inputs.turnVelocityRadPerSec = m_turnSim.getAngularVelocityRadPerSec();
    inputs.turnAppliedVolts = m_turnAppliedVolts;
    inputs.turnCurrentAmps = Math.abs(m_turnSim.getCurrentDrawAmps());
    inputs.turnMotorIsConnected = true;
    inputs.turnEncoderIsConnected = true;
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    m_driveClosedLoop = true;
    m_driveSetpointRadPerSec = velocityRadPerSec;
  }

  @Override
  public void setTurnPosition(Rotation2d position) {
    m_turnClosedLoop = true;
    m_turnPID.setSetpoint(MathUtil.angleModulus(position.getRadians()));
  }

  @Override
  public void stop() {
    m_driveClosedLoop = false;
    m_turnClosedLoop = false;
    m_driveAppliedVolts = 0.0;
    m_turnAppliedVolts = 0.0;
  }
}
