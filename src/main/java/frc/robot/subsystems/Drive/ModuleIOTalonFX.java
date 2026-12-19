package frc.robot.subsystems.Drive;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants.CurrentLimitConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.Ports;
import java.util.function.Supplier;

/**
 * Module IO for a Talon FX drive motor, a Talon FX turn motor, and a CANcoder.
 *
 * <p>The turn Talon uses the CANcoder directly as its feedback sensor (RemoteCANcoder), so the
 * module angle is always absolute and there is no "reset the turn motor at boot" step.
 */
public class ModuleIOTalonFX implements ModuleIO {
  private final TalonFX m_driveTalon;
  private final TalonFX m_turnTalon;
  private final CANcoder m_cancoder;

  private final StatusSignal<Angle> m_drivePosition;
  private final StatusSignal<AngularVelocity> m_driveVelocity;
  private final StatusSignal<Voltage> m_driveAppliedVolts;
  private final StatusSignal<Current> m_driveCurrent;

  private final StatusSignal<Angle> m_turnAbsolutePosition; // CANcoder
  private final StatusSignal<Angle> m_turnPosition;
  private final StatusSignal<AngularVelocity> m_turnVelocity;
  private final StatusSignal<Voltage> m_turnAppliedVolts;
  private final StatusSignal<Current> m_turnCurrent;

  private final VelocityVoltage m_driveControl = new VelocityVoltage(0.0).withEnableFOC(false);
  private final PositionVoltage m_turnControl = new PositionVoltage(0.0).withEnableFOC(false);

  public ModuleIOTalonFX(int index) {
    switch (index) {
      case 0:
        m_driveTalon = new TalonFX(Ports.kFrontLeftDrive, Ports.kDriveCanivoreName);
        m_turnTalon = new TalonFX(Ports.kFrontLeftTurn, Ports.kDriveCanivoreName);
        m_cancoder = new CANcoder(Ports.kFrontLeftCancoder, Ports.kDriveCanivoreName);
        break;
      case 1:
        m_driveTalon = new TalonFX(Ports.kFrontRightDrive, Ports.kDriveCanivoreName);
        m_turnTalon = new TalonFX(Ports.kFrontRightTurn, Ports.kDriveCanivoreName);
        m_cancoder = new CANcoder(Ports.kFrontRightCancoder, Ports.kDriveCanivoreName);
        break;
      case 2:
        m_driveTalon = new TalonFX(Ports.kBackLeftDrive, Ports.kDriveCanivoreName);
        m_turnTalon = new TalonFX(Ports.kBackLeftTurn, Ports.kDriveCanivoreName);
        m_cancoder = new CANcoder(Ports.kBackLeftCancoder, Ports.kDriveCanivoreName);
        break;
      case 3:
        m_driveTalon = new TalonFX(Ports.kBackRightDrive, Ports.kDriveCanivoreName);
        m_turnTalon = new TalonFX(Ports.kBackRightTurn, Ports.kDriveCanivoreName);
        m_cancoder = new CANcoder(Ports.kBackRightCancoder, Ports.kDriveCanivoreName);
        break;
      default:
        throw new RuntimeException("Invalid module index");
    }

    // ---------------- CANcoder ----------------
    var cancoderConfig = new CANcoderConfiguration();
    // Report angle from -0.5 to +0.5 rotations (-180 to +180 degrees).
    cancoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
    cancoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
    // This is ADDED to the raw reading. Old code set this in Phoenix Tuner; now it is in code.
    cancoderConfig.MagnetSensor.MagnetOffset = DriveConstants.kEncoderOffsets[index];
    applyWithRetry(() -> m_cancoder.getConfigurator().apply(cancoderConfig));

    // ---------------- Drive motor ----------------
    var driveConfig = new TalonFXConfiguration();
    driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    driveConfig.MotorOutput.Inverted =
        DriveConstants.kDriveInverted
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    // Makes the Talon report WHEEL position and velocity instead of motor.
    driveConfig.Feedback.SensorToMechanismRatio = DriveConstants.kDriveGearRatio;
    driveConfig.Slot0.kS = DriveConstants.kDriveKS.getAsDouble();
    driveConfig.Slot0.kV = DriveConstants.kDriveKV.getAsDouble();
    driveConfig.Slot0.kP = DriveConstants.kDriveKP.getAsDouble();
    driveConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    driveConfig.CurrentLimits.SupplyCurrentLimit =
        CurrentLimitConstants.kDriveDefaultSupplyCurrentLimit;
    driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    driveConfig.CurrentLimits.StatorCurrentLimit =
        CurrentLimitConstants.kDriveDefaultStatorCurrentLimit;
    applyWithRetry(() -> m_driveTalon.getConfigurator().apply(driveConfig));
    m_driveTalon.setPosition(0.0);

    // ---------------- Turn motor ----------------
    var turnConfig = new TalonFXConfiguration();
    turnConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    turnConfig.MotorOutput.Inverted =
        DriveConstants.kTurnInverted
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    // Use the CANcoder as the feedback sensor. Motor turns kTurnGearRatio times per module turn.
    turnConfig.Feedback.FeedbackRemoteSensorID = m_cancoder.getDeviceID();
    turnConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
    turnConfig.Feedback.RotorToSensorRatio = DriveConstants.kTurnGearRatio;
    turnConfig.Feedback.SensorToMechanismRatio = 1.0;
    turnConfig.ClosedLoopGeneral.ContinuousWrap = true; // take the short way around
    turnConfig.Slot0.kP = DriveConstants.kTurnKP.getAsDouble();
    turnConfig.Slot0.kD = DriveConstants.kTurnKD.getAsDouble();
    turnConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    turnConfig.CurrentLimits.SupplyCurrentLimit =
        CurrentLimitConstants.kTurnDefaultSupplyCurrentLimit;
    turnConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    turnConfig.CurrentLimits.StatorCurrentLimit =
        CurrentLimitConstants.kTurnDefaultStatorCurrentLimit;
    applyWithRetry(() -> m_turnTalon.getConfigurator().apply(turnConfig));

    // ---------------- Signals ----------------
    m_drivePosition = m_driveTalon.getPosition();
    m_driveVelocity = m_driveTalon.getVelocity();
    m_driveAppliedVolts = m_driveTalon.getMotorVoltage();
    m_driveCurrent = m_driveTalon.getSupplyCurrent();

    m_turnAbsolutePosition = m_cancoder.getAbsolutePosition();
    m_turnPosition = m_turnTalon.getPosition();
    m_turnVelocity = m_turnTalon.getVelocity();
    m_turnAppliedVolts = m_turnTalon.getMotorVoltage();
    m_turnCurrent = m_turnTalon.getSupplyCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(
        100.0, m_drivePosition, m_driveVelocity, m_turnPosition);
    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        m_driveAppliedVolts,
        m_driveCurrent,
        m_turnAbsolutePosition,
        m_turnVelocity,
        m_turnAppliedVolts,
        m_turnCurrent);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        m_drivePosition,
        m_driveVelocity,
        m_driveAppliedVolts,
        m_driveCurrent,
        m_turnAbsolutePosition,
        m_turnPosition,
        m_turnVelocity,
        m_turnAppliedVolts,
        m_turnCurrent);

    inputs.drivePositionRad = m_drivePosition.getValue().in(Radians);
    inputs.driveVelocityRadPerSec = m_driveVelocity.getValue().in(RadiansPerSecond);
    inputs.driveAppliedVolts = m_driveAppliedVolts.getValue().in(Volts);
    inputs.driveCurrentAmps = m_driveCurrent.getValue().in(Amps);
    inputs.driveMotorIsConnected = m_driveVelocity.getStatus().isOK();

    inputs.turnAbsolutePosition = new Rotation2d(m_turnAbsolutePosition.getValue());
    inputs.turnPosition = new Rotation2d(m_turnPosition.getValue());
    inputs.turnVelocityRadPerSec = m_turnVelocity.getValue().in(RadiansPerSecond);
    inputs.turnAppliedVolts = m_turnAppliedVolts.getValue().in(Volts);
    inputs.turnCurrentAmps = m_turnCurrent.getValue().in(Amps);
    inputs.turnMotorIsConnected = m_turnPosition.getStatus().isOK();
    inputs.turnEncoderIsConnected = m_turnAbsolutePosition.getStatus().isOK();
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    m_driveTalon.setControl(m_driveControl.withVelocity(RadiansPerSecond.of(velocityRadPerSec)));
  }

  @Override
  public void setTurnPosition(Rotation2d position) {
    m_turnTalon.setControl(m_turnControl.withPosition(position.getMeasure()));
  }

  @Override
  public void stop() {
    m_driveTalon.stopMotor();
    m_turnTalon.stopMotor();
  }

  /** Config applies can fail on a busy bus, so try a few times. */
  private static void applyWithRetry(Supplier<StatusCode> apply) {
    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < 5 && !status.isOK(); i++) {
      status = apply.get();
    }
    if (!status.isOK()) {
      System.out.println("Swerve config failed: " + status);
    }
  }
}
