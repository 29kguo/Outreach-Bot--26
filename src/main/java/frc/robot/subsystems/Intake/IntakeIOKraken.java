package frc.robot.subsystems.Intake;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

public class IntakeIOKraken implements IntakeIO {
  private TalonFX m_motor;
  private VelocityVoltage m_velocityControl = new VelocityVoltage(0).withEnableFOC(true);

  public IntakeIOKraken(int Port, CANBus bus) {
    m_motor = new TalonFX(Port, bus);
  }

  @Override
  public void updateInputs(IntakeInputs inputs) {
    inputs.voltage = m_motor.getSupplyVoltage().getValueAsDouble();
    inputs.current = m_motor.getSupplyCurrent().getValueAsDouble();
    inputs.output = m_motor.getMotorVoltage().getValueAsDouble();
    inputs.velocity = m_motor.getVelocity().getValueAsDouble();
  }

  @Override
  public void setVelocity(double velocity) {
    m_motor.setControl(m_velocityControl.withVelocity(velocity));
  }

  @Override
  public void setCurrentLimits(double supplyLimit) {}

  @Override
  public void setPIDFF(double kP, double kI, double kD, double kS) {}
}
