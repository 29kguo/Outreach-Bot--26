package frc.robot.subsystems.Shooter;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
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

public class ShooterIOKraken implements ShooterIO {
  private TalonFX m_feeder1motor;
  private TalonFX m_feeder2motor;
  private TalonFXConfiguration m_config;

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

  public ShooterIOKraken(int Port1, int Port2, MotorAlignmentValue alignment, CANBus bus) {
    m_feeder1motor = new TalonFX(Port1, bus);
    m_feeder2motor = new TalonFX(Port2, bus);

    var currentLimits =
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(CurrentLimitConstants.kShooterDefaultSupplyLimit)
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(CurrentLimitConstants.kShooterDefaultStatorLimit);

    var motorOutput = new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Coast);

    m_config =
        new TalonFXConfiguration().withCurrentLimits(currentLimits).withMotorOutput(motorOutput);

    StatusCode applied = m_feeder1motor.getConfigurator().apply(m_config);
    int i = 0;

    while (!applied.isOK() && i < 10) {
      applied = m_feeder1motor.getConfigurator().apply(m_config);
      i++;
    }

    applied = m_feeder2motor.getConfigurator().apply(m_config);
    i = 0;

    while (!applied.isOK() && i < 10) {
      applied = m_feeder2motor.getConfigurator().apply(m_config);
      i++;
    }

    m_feeder2motor.setControl(new Follower(Port1, MotorAlignmentValue.Aligned));

    m_leftConnected = m_feeder1motor.getConnectedMotor();
    m_rightConnected = m_feeder2motor.getConnectedMotor();

    m_leftVoltage = m_feeder1motor.getMotorVoltage();
    m_rightVoltage = m_feeder2motor.getMotorVoltage();

    m_leftVelocity = m_feeder1motor.getVelocity();
    m_rightVelocity = m_feeder2motor.getVelocity();

    m_leftSupplyCurrent = m_feeder1motor.getSupplyCurrent();
    m_rightSupplyCurrent = m_feeder2motor.getSupplyCurrent();

    m_leftStatorCurrent = m_feeder1motor.getStatorCurrent();
    m_rightStatorCurrent = m_feeder2motor.getStatorCurrent();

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
        m_leftVelocity,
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
    m_feeder1motor.setControl(m_velocityControl.withVelocity(velocity));
    m_desired = velocity;
  }

  @Override
  public void setCurrentLimits(double supplyLimit) {
    m_feeder1motor
        .getConfigurator()
        .apply(m_config.CurrentLimits.withSupplyCurrentLimit(supplyLimit), 0.0);
    m_feeder2motor
        .getConfigurator()
        .apply(m_config.CurrentLimits.withSupplyCurrentLimit(supplyLimit), 0.0);
  }

  @Override
  public void setPIDFF(int slot, double p, double i, double d, double kv) {
    var configs = new SlotConfigs().withKP(p).withKI(i).withKD(d).withKV(kv);
    configs.SlotNumber = slot;

    m_feeder1motor.getConfigurator().apply(configs, 0.0);
    m_feeder2motor.getConfigurator().apply(configs, 0.0);
  }
}
