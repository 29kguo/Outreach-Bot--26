package frc.robot.subsystems.Shooter;

import com.ctre.phoenix6.hardware.TalonFX;

public class ShooterIOKraken implements ShooterIO {
  private TalonFX m_feedermotor;

  public ShooterIOKraken(int Port) {
    m_feedermotor = new TalonFX(Port);
  }

  @Override
  public void updateInputs(ShooterInputs inputs) {
    inputs.voltage = m_feedermotor.getSupplyVoltage().getValueAsDouble();
    inputs.current = m_feedermotor.getSupplyCurrent().getValueAsDouble();
    inputs.output = m_feedermotor.getMotorVoltage().getValueAsDouble();
  }

  @Override
  public void setVoltage(double volt) {
    m_feedermotor.setVoltage(volt);
  }

  @Override
  public void setCurrentLimits(double supplyLimit) {
    // m_feedermotor
    //   .getConfigurator()
    //   .apply(m_shooterConfig.Cuu)
  }

  @Override
  public void setPIDFF(double kP, double kI, double kD, double kS) {
    //     var config = new SlotConfigs().withKP(p).withKI(i).withKD(d);
    // config.SlotNumber = 0;

    // m_voltageOutput.withFeedForward(ks);

    // m_motor.getConfigurator().apply(config, 0.0);
  }
}
