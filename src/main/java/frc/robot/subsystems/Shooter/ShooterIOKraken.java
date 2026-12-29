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
  private TalonFXConfiguration m_upperConfig;
  private TalonFXConfiguration m_lowerConfig;

  private VelocityVoltage m_velocityControl = new VelocityVoltage(0).withEnableFOC(true);

  private StatusSignal<ConnectedMotorValue> m_lowerConnected;
  private StatusSignal<ConnectedMotorValue> m_upperConnected;

  private StatusSignal<Voltage> m_lowerVoltage;
  private StatusSignal<Voltage> m_upperVoltage;

  private StatusSignal<AngularVelocity> m_lowerVelocity;
  private StatusSignal<AngularVelocity> m_upperVelocity;

  private StatusSignal<Current> m_lowerSupplyCurrent;
  private StatusSignal<Current> m_upperSupplyCurrent;

  private StatusSignal<Current> m_lowerStatorCurrent;
  private StatusSignal<Current> m_upperStatorCurrent;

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

    var upperFeedback =
        new FeedbackConfigs().withSensorToMechanismRatio(ShooterConstants.kGearRatioUpper);

    var lowerFeedback =
        new FeedbackConfigs().withSensorToMechanismRatio(ShooterConstants.kGearRatioLower);

    m_upperConfig =
        new TalonFXConfiguration()
            .withCurrentLimits(currentLimits)
            .withMotorOutput(motorOutput)
            .withFeedback(upperFeedback);
    m_lowerConfig =
        new TalonFXConfiguration()
            .withCurrentLimits(currentLimits)
            .withMotorOutput(motorOutput)
            .withFeedback(lowerFeedback);

    StatusCode applied = m_upperMotor.getConfigurator().apply(m_upperConfig);
    int i = 0;

    while (!applied.isOK() && i < 10) {
      applied = m_upperMotor.getConfigurator().apply(m_upperConfig);
      i++;
    }

    applied = m_lowerMotor.getConfigurator().apply(m_lowerConfig);
    i = 0;

    while (!applied.isOK() && i < 10) {
      applied = m_lowerMotor.getConfigurator().apply(m_lowerConfig);
      i++;
    }

    m_lowerMotor.setControl(new Follower(Port1, MotorAlignmentValue.Aligned));

    m_upperConnected = m_upperMotor.getConnectedMotor();
    m_lowerConnected = m_lowerMotor.getConnectedMotor();

    m_upperVoltage = m_upperMotor.getMotorVoltage();
    m_lowerVoltage = m_lowerMotor.getMotorVoltage();

    m_upperVelocity = m_upperMotor.getVelocity();
    m_lowerVelocity = m_lowerMotor.getVelocity();

    m_upperSupplyCurrent = m_upperMotor.getSupplyCurrent();
    m_lowerSupplyCurrent = m_lowerMotor.getSupplyCurrent();

    m_upperStatorCurrent = m_upperMotor.getStatorCurrent();
    m_lowerStatorCurrent = m_lowerMotor.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50,
        m_lowerConnected,
        m_upperConnected,
        m_lowerVoltage,
        m_upperVoltage,
        m_lowerVelocity,
        m_upperVelocity,
        m_lowerSupplyCurrent,
        m_upperSupplyCurrent,
        m_lowerStatorCurrent,
        m_upperStatorCurrent);
  }

  @Override
  public void updateInputs(ShooterInputs inputs) {
    BaseStatusSignal.refreshAll(
        m_lowerVoltage,
        m_upperVoltage,
        m_lowerVelocity,
        m_upperVelocity,
        m_lowerConnected,
        m_upperConnected,
        m_lowerSupplyCurrent,
        m_upperSupplyCurrent,
        m_lowerStatorCurrent,
        m_upperStatorCurrent);
    inputs.lowerConnected = m_lowerConnected.getValue() != ConnectedMotorValue.Unknown;
    inputs.lowerVoltage = m_lowerVoltage.getValue().in(Volts);
    inputs.upperVelocityRPS = m_lowerVelocity.getValue().in(RotationsPerSecond);
    inputs.lowerSupplyCurrent = m_lowerSupplyCurrent.getValue().in(Amps);
    inputs.lowerStatorCurrent = m_lowerStatorCurrent.getValue().in(Amps);
    inputs.lowerDesired = m_desired;

    inputs.upperConnected = m_upperConnected.getValue() != ConnectedMotorValue.Unknown;
    inputs.upperVoltage = m_upperVoltage.getValue().in(Volts);
    inputs.lowerVelocityRPS = m_upperVelocity.getValue().in(RotationsPerSecond);
    inputs.upperSupplyCurrent = m_upperSupplyCurrent.getValue().in(Amps);
    inputs.upperStatorCurrent = m_upperStatorCurrent.getValue().in(Amps);
    inputs.upperDesired = m_desired;
  }

  @Override
  public void setVelocity(double velocity) {
    m_upperMotor.setControl(m_velocityControl.withVelocity(velocity));
    m_lowerMotor.setControl(m_velocityControl.withVelocity(velocity));
    m_desired = velocity;
  }

  @Override
  public void setVoltage(double volts) {
    m_upperMotor.setVoltage(volts);
    m_lowerMotor.setVoltage(volts);
  }

  @Override
  public void setCurrentLimits(double supplyLimit) {
    m_upperMotor
        .getConfigurator()
        .apply(m_upperConfig.CurrentLimits.withSupplyCurrentLimit(supplyLimit), 0.0);
    m_lowerMotor
        .getConfigurator()
        .apply(m_lowerConfig.CurrentLimits.withSupplyCurrentLimit(supplyLimit), 0.0);
  }

  @Override
  public void setPIDFF(
      int slot,
      double p,
      double i,
      double d,
      double upperKv,
      double upperKs,
      double lowerKv,
      double lowerKs) {
    var upperConfigs =
        new SlotConfigs().withKP(p).withKI(i).withKD(d).withKV(upperKv).withKS(upperKs);
    var lowerConfigs =
        new SlotConfigs().withKP(p).withKI(i).withKD(d).withKV(lowerKv).withKS(lowerKs);
    upperConfigs.SlotNumber = slot;
    lowerConfigs.SlotNumber = slot;

    m_upperMotor.getConfigurator().apply(upperConfigs, 0.0);
    m_lowerMotor.getConfigurator().apply(lowerConfigs, 0.0);
  }

  @Override
  public void setSlot(int slot) {
    slot = 0;
  }
}
