package frc.robot.subsystems.Intake;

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
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ConnectedMotorValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants.CurrentLimitConstants;
import frc.robot.Constants.IntakeConstants;

public class IntakeIOKraken implements IntakeIO {
  private TalonFX m_motor;
  private TalonFXConfiguration m_config;

  private VelocityVoltage m_velocityControl = new VelocityVoltage(0).withEnableFOC(true);

  private StatusSignal<ConnectedMotorValue> m_connected;

  private StatusSignal<Voltage> m_voltage;

  private StatusSignal<AngularVelocity> m_velocity;

  private StatusSignal<Current> m_supplyCurrent;

  private StatusSignal<Current> m_statorCurrent;

  private double m_desired = 0.0;

  public IntakeIOKraken(int Port, CANBus bus) {
    m_motor = new TalonFX(Port, bus);
    var currentLimits =
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(CurrentLimitConstants.kIntakeDefaultSupplyLimit)
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(CurrentLimitConstants.kIntakeDefaultStatorLimit);

    var motorOutput = new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake);

    var feedback = new FeedbackConfigs().withSensorToMechanismRatio(IntakeConstants.kGearRatio);

    m_config =
        new TalonFXConfiguration()
            .withCurrentLimits(currentLimits)
            .withMotorOutput(motorOutput)
            .withFeedback(feedback);

    StatusCode applied = m_motor.getConfigurator().apply(m_config);
    int i = 0;

    while (!applied.isOK() && i < 10) {
      applied = m_motor.getConfigurator().apply(m_config);
      i++;
    }

    m_connected = m_motor.getConnectedMotor();

    m_voltage = m_motor.getMotorVoltage();

    m_velocity = m_motor.getVelocity();

    m_supplyCurrent = m_motor.getSupplyCurrent();

    m_statorCurrent = m_motor.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50, m_connected, m_voltage, m_velocity, m_supplyCurrent, m_statorCurrent);
  }

  @Override
  public void updateInputs(IntakeInputs inputs) {
    BaseStatusSignal.refreshAll(
        m_voltage, m_velocity, m_connected, m_supplyCurrent, m_statorCurrent);
    inputs.connected = m_connected.getValue() != ConnectedMotorValue.Unknown;
    inputs.voltage = m_voltage.getValue().in(Volts);
    inputs.velocityRPS = m_velocity.getValue().in(RotationsPerSecond);
    inputs.supplyCurrent = m_supplyCurrent.getValue().in(Amps);
    inputs.statorCurrent = m_statorCurrent.getValue().in(Amps);
    inputs.desired = m_desired;
  }

  @Override
  public void setVelocity(double velocity) {
    m_motor.setControl(m_velocityControl.withVelocity(velocity));
    m_desired = velocity;
  }

  @Override
  public void setVoltage(double volts) {
    m_motor.setVoltage(volts);
  }

  @Override
  public void setCurrentLimits(double supplyLimit) {
    m_motor
        .getConfigurator()
        .apply(m_config.CurrentLimits.withSupplyCurrentLimit(supplyLimit), 0.0);
  }

  @Override
  public void setPIDFF(int slot, double p, double i, double d, double kv, double ks) {
    var configs = new SlotConfigs().withKP(p).withKI(i).withKD(d).withKV(kv).withKS(ks);
    configs.SlotNumber = slot;

    m_motor.getConfigurator().apply(configs, 0.0);
  }

  @Override
  public void setSlot(int slot) {
    slot = 0;
  }
}
