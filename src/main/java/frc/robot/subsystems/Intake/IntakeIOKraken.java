package frc.robot.subsystems.Intake;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;

public class IntakeIOKraken implements IntakeIO {
  private TalonFX m_motor;

  public IntakeIOKraken(int Port, CANBus bus) {
    m_motor = new TalonFX(Port, bus);
  }

  @Override
  public void updateInputs(IntakeInputs inputs) {
    inputs.voltage = m_motor.getSupplyVoltage().getValueAsDouble();
    inputs.current = m_motor.getSupplyCurrent().getValueAsDouble();
    inputs.output = m_motor.getMotorVoltage().getValueAsDouble();
  }

  @Override
  public void setVoltage(double volt) {
    m_motor.setVoltage(volt);
  }

  @Override
  public void setCurrentLimits(double supplyLimit) {}

  @Override
  public void setPIDFF(double kP, double kI, double kD, double kS) {}
}
