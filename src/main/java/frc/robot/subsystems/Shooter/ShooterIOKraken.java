package frc.robot.subsystems.Shooter;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

public class ShooterIOKraken implements ShooterIO {
  private TalonFX m_feeder1motor;
  private TalonFX m_feeder2motor;
  private VelocityVoltage m_velocityControl = new VelocityVoltage(0).withEnableFOC(true);

  public ShooterIOKraken(int Port1, int Port2, MotorAlignmentValue alignment, CANBus bus) {
    m_feeder1motor = new TalonFX(Port1, bus);
    m_feeder2motor = new TalonFX(Port2, bus);

    m_feeder2motor.setControl(new Follower(Port1, alignment));
  }

  @Override
  public void updateInputs(ShooterInputs inputs) {
    inputs.motor1voltage = m_feeder1motor.getSupplyVoltage().getValueAsDouble();
    inputs.motor1current = m_feeder1motor.getSupplyCurrent().getValueAsDouble();
    inputs.motor1output = m_feeder1motor.getMotorVoltage().getValueAsDouble();
    inputs.motor1velocity = m_feeder1motor.getVelocity().getValueAsDouble();

    inputs.motor2voltage = m_feeder2motor.getSupplyVoltage().getValueAsDouble();
    inputs.motor2current = m_feeder2motor.getSupplyCurrent().getValueAsDouble();
    inputs.motor2output = m_feeder2motor.getMotorVoltage().getValueAsDouble();
    inputs.motor2velocity = m_feeder2motor.getVelocity().getValueAsDouble();
  }

  @Override
  public void setVelocity(double velocity) {
    m_feeder1motor.setControl(m_velocityControl.withVelocity(velocity));
  }

  @Override
  public void setCurrentLimits(double supplyLimit) {
    // m_feeder1motor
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
