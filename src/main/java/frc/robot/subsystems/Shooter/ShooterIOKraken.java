package frc.robot.subsystems.Shooter;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.SlotConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ConnectedMotorValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants.CurrentLimitConstants;
import frc.robot.Constants.ShooterConstants;

public class ShooterIOKraken implements ShooterIO {
  private TalonFX m_upperMotor;
  private TalonFX m_lowerMotor;
  private TalonFXConfiguration m_configUpper;
  private TalonFXConfiguration m_configLower;

  private VelocityVoltage m_velocityControl = new VelocityVoltage(0).withEnableFOC(true);

  private StatusSignal<ConnectedMotorValue> m_leftConnected;
  private StatusSignal<ConnectedMotorValue> m_rightConnected;

  private StatusSignal<Voltage> m_leftVoltage;
  private StatusSignal<Voltage> m_rightVoltage;

  private StatusSignal<AngularVelocity> m_leftVelocity;
  private StatusSignal<AngularVelocity> m_rightVelocity;

  private StatusSignal<Current> m_leftSupplyCurrent;
  private StatusSignal<Current> m_rightSupplyCurrent;

  private StatusSignal<Current> m_leftStatorCurrent;
  private StatusSignal<Current> m_rightStatorCurrent;

  private double m_desired = 0.0;

  public ShooterIOKraken(int Port1, int Port2, CANBus bus) {
    m_upperMotor = new TalonFX(Port1, bus);
    m_lowerMotor = new TalonFX(Port2, bus);

    var currentLimits =
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(CurrentLimitConstants.kShooterDefaultSupplyLimit)
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(CurrentLimitConstants.kShooterDefaultStatorLimit);

    var motorOutput = new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake);

    var feedbackUpper =
        new FeedbackConfigs().withSensorToMechanismRatio(ShooterConstants.kGearRatioUpper);

    var feedbackLower =
        new FeedbackConfigs().withSensorToMechanismRatio(ShooterConstants.kGearRatioLower);

    m_configUpper =
        new TalonFXConfiguration()
            .withCurrentLimits(currentLimits)
            .withMotorOutput(motorOutput)
            .withFeedback(feedbackUpper);
    m_configLower =
        new TalonFXConfiguration()
            .withCurrentLimits(currentLimits)
            .withMotorOutput(motorOutput)
            .withFeedback(feedbackLower);

    StatusCode applied = m_upperMotor.getConfigurator().apply(m_configUpper);
    int i = 0;

    while (!applied.isOK() && i < 10) {
      applied = m_upperMotor.getConfigurator().apply(m_configUpper);
      i++;
    }

    applied = m_lowerMotor.getConfigurator().apply(m_configLower);
    i = 0;

    while (!applied.isOK() && i < 10) {
      applied = m_lowerMotor.getConfigurator().apply(m_configLower);
      i++;
    }

    m_lowerMotor.setControl(new Follower(Port1, MotorAlignmentValue.Aligned));

    m_leftConnected = m_upperMotor.getConnectedMotor();
    m_rightConnected = m_lowerMotor.getConnectedMotor();

    m_leftVoltage = m_upperMotor.getMotorVoltage();
    m_rightVoltage = m_lowerMotor.getMotorVoltage();

    m_leftVelocity = m_upperMotor.getVelocity();
    m_rightVelocity = m_lowerMotor.getVelocity();

    m_leftSupplyCurrent = m_upperMotor.getSupplyCurrent();
    m_rightSupplyCurrent = m_lowerMotor.getSupplyCurrent();

    m_leftStatorCurrent = m_upperMotor.getStatorCurrent();
    m_rightStatorCurrent = m_lowerMotor.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50,
        m_leftConnected,
        m_rightConnected,
        m_leftVoltage,
        m_rightVoltage,
        m_leftVelocity,
        m_rightVelocity,
        m_leftSupplyCurrent,
        m_rightSupplyCurrent,
        m_leftStatorCurrent,
        m_rightStatorCurrent);
  }

  @Override
  public void updateInputs(ShooterInputs inputs) {
    BaseStatusSignal.refreshAll(
        m_leftVoltage,
        m_rightVoltage,
        m_leftVelocity,
        m_rightVelocity,
        m_leftConnected,
        m_rightConnected,
        m_leftSupplyCurrent,
        m_rightSupplyCurrent,
        m_leftStatorCurrent,
        m_rightStatorCurrent);
    inputs.leftConnected = m_leftConnected.getValue() != ConnectedMotorValue.Unknown;
    inputs.leftVoltage = m_leftVoltage.getValue().in(Volts);
    inputs.leftVelocityRPS = m_leftVelocity.getValue().in(RotationsPerSecond);
    inputs.leftSupplyCurrent = m_leftSupplyCurrent.getValue().in(Amps);
    inputs.leftStatorCurrent = m_leftStatorCurrent.getValue().in(Amps);
    inputs.leftDesired = m_desired;

    inputs.rightConnected = m_rightConnected.getValue() != ConnectedMotorValue.Unknown;
    inputs.rightVoltage = m_rightVoltage.getValue().in(Volts);
    inputs.rightVelocityRPS = m_rightVelocity.getValue().in(RotationsPerSecond);
    inputs.rightSupplyCurrent = m_rightSupplyCurrent.getValue().in(Amps);
    inputs.rightStatorCurrent = m_rightStatorCurrent.getValue().in(Amps);
    inputs.rightDesired = m_desired;
  }

  @Override
  public void setVelocity(double velocity) {
    m_upperMotor.setControl(m_velocityControl.withVelocity(velocity));
    m_desired = velocity;
  }

  @Override
  public void setCurrentLimits(double supplyLimit) {
    m_upperMotor
        .getConfigurator()
        .apply(m_configUpper.CurrentLimits.withSupplyCurrentLimit(supplyLimit), 0.0);
    m_lowerMotor
        .getConfigurator()
        .apply(m_configUpper.CurrentLimits.withSupplyCurrentLimit(supplyLimit), 0.0);
  }

  @Override
  public void setPIDFF(int slot, double p, double i, double d, double kv, double ks) {
    var configs = new SlotConfigs().withKP(p).withKI(i).withKD(d).withKV(kv).withKS(ks);
    configs.SlotNumber = slot;

    m_upperMotor.getConfigurator().apply(configs, 0.0);
    m_lowerMotor.getConfigurator().apply(configs, 0.0);
  }

  @Override
  public void setSlot(int slot) {
    slot = 0;
  }
}
