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
    ;
    inputs.current = m_feedermotor.getMotorOutputStatus().getValueAsDouble();
    inputs.output = m_feedermotor.getMotorVoltage().getValueAsDouble();
  }

  @Override
  public void setVoltage(double volt) {
    m_feedermotor.setVoltage(volt);
  }

  @Override
  public void setCurrentLimits(double supplyLimit) {}

  @Override
  public void setPIDFF(double kP, double kI, double kD, double kS) {}
}
